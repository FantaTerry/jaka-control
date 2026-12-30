// field driver.cpp 182..197
 void ok(int rc,const char* name){
  if(rc)throw runtime_error(string(names[id])+"_"+name+"_"+to_string(rc));
  check();
 }
 void connect(){
  check();int rc=r.login_in(ips[id]);login=rc==0;ok(rc,"login");
  identity(id);
  char version[512]{};
  ok(r.get_sdk_version(version),"version");
  verify(string(version,strnlen(version,sizeof version)).find("V2.3.2dev_linux")!=string::npos,"sdk_version");
 }
 RobotStatus inspect(){
// field driver.cpp 199..218
  check();RobotStatus s{};
  s.errcode=s.emergency_stop=s.protective_stop=s.drag_status=-1;s.on_soft_limit=1;
  ok(r.get_robot_status(&s),"status");
  require_zero(s.emergency_stop,"emergency_stop","power_state_or_frame");
  require_zero(s.protective_stop,"protective_stop","power_state_or_frame");
  require_zero(s.on_soft_limit,"on_soft_limit","power_state_or_frame");
  require_zero(s.errcode,"controller_error","power_state_or_frame");
  require_zero(s.drag_status,"drag_mode","power_state_or_frame");
  require_zero(s.torq_sensor_monitor_data.errcode,"wrench_error","power_state_or_frame");
  verify(s.powered_on==1&&s.enabled==1&&s.inpos==1&&s.is_socket_connect==1&&
   s.current_tool_id==(id?1u:2u)&&s.current_user_id==1u&&s.torq_sensor_monitor_data.status==1,"power_state_or_frame");
  for(auto& m:s.robot_monitor_data.jointMonitorData)verify(near(m.instVel,0,arm_pose_limits::status_vel_tol),"not_still");
  RobotStatus_simple v{};v.errcode=-1;ok(r.get_robot_status_simple(&v),"simple");
  RobotState z{-1,-1,-1};ok(r.get_robot_state(&z),"robot_state");
  verify(v.powered_on==1&&v.enabled==1&&!v.errcode&&z.poweredOn==1&&z.servoEnabled==1&&!z.estoped,"state_mismatch");
  BOOL active=-1,force=-1; ProgramState p=PROGRAM_PAUSED;
  ok(r.is_in_servomove(&active,0),"servo_prepost");ok(r.get_program_state(&p),"program");
  ok(r.get_ft_ctrl_mode(&force),"force");
  char file[256]{};file[0]='?';ok(r.get_loaded_program(file,255),"loaded");
  verify(!active&&!force&&p==PROGRAM_IDLE&&!file[0],"occupied");
  MotionStatus m{};m.queue=m.active_queue=m.queue_full=m.paused=m.isOnLimit=m.isInEstop=m.isInCollision=-1;
  ok(r.get_motion_status(&m),"queue");
  require_zero(m.isInEstop,"motion_estop","motion_status");
  require_zero(m.isOnLimit,"motion_limit","motion_status");
  require_zero(m.isInCollision,"motion_collision","motion_status");
  verify(m.inpos==1&&!m.queue&&!m.active_queue&&!m.queue_full&&!m.paused,"motion_status");
  return s;
 }
// field driver.cpp 308..334
 void readWarm(Sample& s,NS limit){
  do{
   check();s.a={};s.b={};s.st={};
#ifdef TRACKING
   s.begin=mono();
#endif
   s.pre=r.edg_stat_details(s.a.data());
   s.lo=mono();s.stat=r.edg_get_stat(&s.st,0);s.hi=mono();
   s.post=r.edg_stat_details(s.b.data());
   {
    const NS sampled=mono();
    verify(initTrace.size()<4096,"startup_log_full");
    initTrace.push_back({servo,sampled,s.pre,s.stat,s.post,s.a,s.b,
      vec(s.st.jointVal.jVal),vec(s.st.jointVel.jVel),s.begin});
   }
   if(s.pre||s.stat||s.post){
    verify(!clock.seen&&(servo||!startup.frames)&&(s.pre==0||s.pre==-64)&&(s.stat==0||s.stat==-64)&&(s.post==0||s.post==-64),"feedback_rc");
    sleepTo(mono()+200000);continue;
   }
   if(s.a!=s.b)continue;
   auto now=mono();verify(now<=limit,"late_read");
   if(servo){
#ifdef TRACKING
    clock.accept(s.b,now,clock.seen>=3);
#else
    if(clock.seen&&s.b!=clock.key)
     verify(s.b[2]<256&&(s.b[2]+256-clock.key[2])%256==1,"servo_qualification_gap");
    clock.accept(s.b,now);
#endif
   }else startup.accept(s.b,now,clock);
   return;
  }while(mono()<limit);
  throw runtime_error("incoherent_or_absent_frame");
 }
