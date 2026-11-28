#include "mujoco_rl.hpp"
#include <cstdio>

const char* Mujoco_RL::Diverged(int disableflags, const mjData* d)
{
  if (disableflags & mjDSBL_AUTORESET)
    for (mjtWarning w : {mjWARN_BADQACC, mjWARN_BADQVEL, mjWARN_BADQPOS})
      if (d->warning[w].number > 0)
        return mju_warningText(w, d->warning[w].lastinfo);
  
  return nullptr;
}

void Mujoco_RL::sim_thread_func()
{
  if (int nplugin = mjp_pluginCount())
  {
    printf("Built-in plugins:\n");
    for (int i = 0; i < nplugin; ++i) printf("    %s\n", mjp_getPluginAtSlot(i)->name);
  }

  if (plugin_dir_optional) mj_loadAllPluginLibraries(
    plugin_dir_optional->c_str(),
    +[](const char* filename, int first, int count)
    {
      printf("Plugins registered by library '%s':\n", filename);
      for (int i = first; i < first + count; ++i) printf("    %s\n", mjp_getPluginAtSlot(i)->name);
    }
  );

  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultPerturb(&pert);

  sim = std::make_unique<mj::Simulate>(std::make_unique<mj::GlfwAdapter>(), &cam, &opt, &pert, false);

  sim_created.store(true);
  sim->RenderLoop();
}

bool Mujoco_RL::start(const std::string& file_path, const std::string& plugin_dir, const std::vector<std::string>& actuator_names)
{
  printf("MuJoCo version %s\n", mj_versionString());
  if (mjVERSION_HEADER != mj_version()) { printf("ERROR: Headers and library have different versions\n"); return false; }

  if (plugin_dir != "") plugin_dir_optional = plugin_dir;

  const int kErrorLength = 1024; char loadError[kErrorLength] = "";

  mjVFS vfs;
  mj_defaultVFS(&vfs);
  mjSpec* spec = mj_parse(file_path.c_str(), nullptr, &vfs, loadError, kErrorLength);

  if (!spec) printf("Error: Could not parse model: %s\n", loadError);
  else
  {
    if (!(m = mj_compile(spec, &vfs))) printf("%s\n", mjs_getError(spec));
    mj_deleteSpec(spec);
  }
  mj_deleteVFS(&vfs);

  if (!spec || !m) return false;
  if (!(d = mj_makeData(m))) { mj_deleteModel(m); printf("Failed to create model data\n"); return false;}

  for (auto& name : actuator_names)
  {
    actuator a;
    a.name = name;

    if ((a.aid = mj_name2id(m, mjOBJ_ACTUATOR, name.c_str())) == -1)
    {
      printf("Did not find actuator %s\n", name.c_str());
      mj_deleteData(d);
      mj_deleteModel(m);
      return false;
    }

    a.ctrl_adr = m->actuator_ctrladr[a.aid];
    a.jid = m->actuator_trnid[2 * a.aid];

    if (int ctrl_num = m->actuator_ctrlnum[a.aid]; ctrl_num != 1)
    {
      printf("actuator %s has %d control interfaces\n", name.c_str(), ctrl_num);
      mj_deleteData(d);
      mj_deleteModel(m);
      return false;
    }

    actuators.push_back(a);
  }

  gui_thread = std::thread(&Mujoco_RL::sim_thread_func, this);
  while (!sim_created.load()) sleep_seconds(0.001);

  sim->Load(m, d, file_path.c_str());

  did_init = true;
  return true;
}

Mujoco_RL::~Mujoco_RL()
{
  if (!did_init) return;

  sim->exitrequest.store(1);
  gui_thread.join();

  mj_deleteData(d);
  mj_deleteModel(m);
}

void Mujoco_RL::write_actuators(const std::vector<double>& ctrl_values)
{
  if (ctrl_values.size() < actuators.size())
  {
    printf("Error: ctrl_values.size (%ld) < actuators.size (%ld)\n", ctrl_values.size(), actuators.size());
    return;
  }

  for (size_t i = 0; i < actuators.size(); i++) d->ctrl[actuators[i].ctrl_adr] = ctrl_values[i];
}

std::vector<double> Mujoco_RL::read_actuators()
{
  std::vector<double> values(actuators.size() * 3);

  for (uint32_t i = 0; i < actuators.size(); i++)
  {
    int qpos_adr = m->jnt_qposadr[actuators[i].jid];
    int dof_adr  = m->jnt_dofadr[actuators[i].jid];

    values[3*i+0] = d->qpos[qpos_adr];
    values[3*i+1] = d->qvel[dof_adr];
    values[3*i+2] = d->qfrc_actuator[dof_adr];
  }

  return values;
}

bool Mujoco_RL::frame(double dt)
{
  double start_of_frame = get_monotonic_time();

  if (sim->droploadrequest.load()) sim->droploadrequest.store(0);
  if (sim->uiloadrequest.load()) sim->uiloadrequest.store(0);

  // lock the sim mutex
  const std::unique_lock<std::recursive_mutex> lock(sim->mtx);

  last_time = d->time;

  // reset timers on transition between running and paused
  if (sim->run != last_run)
  {
    if (last_run != -1)
    {
      std::memset(d->timer, 0, sizeof(d->timer));
      std::memset(sim->timer_prev_, 0, sizeof(sim->timer_prev_));
    }
    last_run = sim->run;
  }

  // running
  if (sim->run)
  {

    bool stepped = false;

    double startCPU = get_monotonic_time();

    // elapsed CPU and simulation time since last sync
    double elapsedCPU = startCPU - syncCPU;
    double elapsedSim = d->time - syncSim;

    // requested slow-down factor
    double slowdown = 100 / sim->percentRealTime[sim->real_time_index];

    // misalignment condition: distance from target sim time is bigger than syncMisalign
    bool misaligned = std::abs(elapsedCPU / slowdown - elapsedSim) > syncMisalign;

    // out-of-sync (for any reason): reset sync times, step
    if (elapsedSim < 0.0 || elapsedCPU < 0.0 || syncCPU == 0.0 || misaligned || sim->speed_changed)
    {
      // re-sync
      syncCPU           = startCPU;
      syncSim           = d->time;
      sim->speed_changed = false;

      // inject noise
      sim->InjectNoise(sim->key);

      // run single step, let next iteration deal with timing
      mj_step(m, d);

      if (auto message = Diverged(m->opt.disableflags, d)) {sim->run = 0; mju::strcpy_arr(sim->load_error, message);}
      else stepped = true;
    }

    // in-sync: step until ahead of cpu
    else {
      bool   measured = false;
      mjtNum prevSim  = d->time;

      double refreshTime = simRefreshFraction / sim->refresh_rate;

      // step while sim lags behind cpu and within refreshTime
      double time_now = get_monotonic_time();
      while ((d->time - syncSim) * slowdown < time_now - syncCPU && time_now - startCPU < refreshTime)
      {
        // measure slowdown before first step
        if (!measured && elapsedSim)
        {
          sim->measured_slowdown = elapsedCPU / elapsedSim;
          measured = true;
        }

        // inject noise
        sim->InjectNoise(sim->key);

        // call mj_step
        mj_step(m, d);

        if (auto message = Diverged(m->opt.disableflags, d)) {sim->run = 0; mju::strcpy_arr(sim->load_error, message);}
        else stepped = true;

        // break if reset
        if (d->time < prevSim) break;
        time_now = get_monotonic_time();
      }
    }

    // save current state to history buffer
    if (stepped) sim->AddToHistory();
  }

  // paused
  else
  {
    // run mj_forward, to update rendering and joint sliders
    mj_forward(m, d);
    if (sim->pause_update) { mju_copy(d->qacc_warmstart, d->qacc, m->nv); }
    sim->speed_changed = true;
  }

  double dt_frame = get_monotonic_time() - start_of_frame;

  if (dt_frame > 0) sleep_seconds(dt_frame);

  return sim->exitrequest.load() != 2;
}