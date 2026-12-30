// The service lock and pending marker survive the ordinary RPC -> EDG gap.
// Never acquire the service lock here. Verify the inherited open description.
void verify_station_lease(const string& id,const string& digest){
 const char* raw=getenv("JAKA_STATION_FD");
 const char* token=getenv("JAKA_STATION_TOKEN");
 verify(raw&&token&&strlen(token)==32&&strspn(token,"0123456789abcdef")==32,"missing_station_lease");
 const int fd=stoi(raw);
 verify(fd>=3&&to_string(fd)==raw,"station_fd");
 auto private_file=[](const struct stat& s){
  return S_ISREG(s.st_mode)&&s.st_nlink==1&&s.st_uid==geteuid()&&(s.st_mode&0777)==0600;
 };
 auto matches=[&](int f,const string& expected){
  struct stat s{};
  string content(expected.size(),'\0');
  return f>=0&&!fstat(f,&s)&&private_file(s)&&s.st_size==ssize_t(content.size())&&
         pread(f,content.data(),content.size(),0)==s.st_size&&content==expected;
 };
 const int flags=O_RDONLY|O_NOFOLLOW|O_CLOEXEC|O_NONBLOCK;
 const int probe=open("data/.station.lock",flags);
 struct stat a{},b{};
 const bool held=probe>=0&&!fstat(probe,&a)&&!fstat(fd,&b)&&private_file(a)&&
                 a.st_dev==b.st_dev&&a.st_ino==b.st_ino&&
                 flock(probe,LOCK_SH|LOCK_NB)<0&&errno==EWOULDBLOCK;
 if(probe>=0)::close(probe);
 // A different open description, even on this same inode, must fail.
 verify(held&&!flock(fd,LOCK_EX|LOCK_NB)&&!fcntl(fd,F_SETFD,FD_CLOEXEC),"station_lease_lost");
 const int pending=open("data/.station.pending",flags);
 const bool claimed=matches(pending,string(token)+"\n");
 if(pending>=0)::close(pending);
 verify(claimed&&matches(fd,string("B6 ")+token+" "+id+" "+digest+"\n"),"station_job_changed");
}

// Physical locks still exclude older processes. Keep every successful
// descriptor through fork, until the last local worker exits.
void lock_device(const char* path,bool required){
 int flags=O_RDONLY|O_NOFOLLOW|O_CLOEXEC|O_NONBLOCK;
 if(required)flags|=O_DIRECTORY;
 int fd=open(path,flags);
 if(fd<0&&!required&&errno==ENOENT)return;
 if(fd<0)throw runtime_error(string("cannot open device lock: ")+path);
 if(flock(fd,LOCK_EX|LOCK_NB)!=0){
  ::close(fd);
  throw runtime_error(string("device lock unavailable: ")+path);
 }
}

void host(int mask){
 char hostName[128]{};
 verify(sizeof(unsigned long)==8&&gethostname(hostName,sizeof(hostName)-1)==0&&string(hostName)=="helios-desktop","host");
 verify(fs::current_path()==root&&fs::canonical("/proc/self/exe")==fs::path(root)/"build"/binaryName&&
        fs::canonical("data")==fs::path(root)/"data","location");
 verify(!getenv("LD_PRELOAD")&&!getenv("LD_LIBRARY_PATH"),"unclean_runtime");
 ifstream maps("/proc/self/maps");string line;bool mapped=false;
 while(getline(maps,line))if(line.find("libjakaAPI.so")!=string::npos){
  verify(line.size()>=strlen(sdkPath)&&line.compare(line.size()-strlen(sdkPath),strlen(sdkPath),sdkPath)==0,"sdk_path");mapped=true;
 }
 verify(mapped,"library_unverified");
 ifaddrs* list=nullptr;verify(getifaddrs(&list)==0,"interfaces");bool found=false;
 for(auto p=list;p;p=p->ifa_next)if(p->ifa_addr&&p->ifa_addr->sa_family==AF_INET&&
    strcmp(p->ifa_name,"eno1")==0&&reinterpret_cast<sockaddr_in*>(p->ifa_addr)->sin_addr.s_addr==inet_addr(client))found=true;
 freeifaddrs(list);verify(found,"client_ip");
 // Match arm.py. Never create or modify anything in an older worktree.
 lock_device("data",true);
 struct stat owner{};
 verify(::lstat("data/.track-owner",&owner)<0&&errno==ENOENT,"prior_release_unconfirmed");
 for(const char* path:{"/home/admin/edg_gate_test/data",
                       "/home/admin/edg_gate_test/field_20261223/live/.power.lock",
                       "/home/admin/edg_gate_test/field_20261223/live/left.lock",
                       "/home/admin/edg_gate_test/field_20261223/live/right.lock"}){
  lock_device(path,false);
 }
 for(int i=0;i<2;++i){
  if(!(mask&(1<<i)))continue;
  const int p=ports[i];
  int fd=socket(AF_INET,SOCK_DGRAM,0);verify(fd>=0,"socket");
  sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(p);a.sin_addr.s_addr=htonl(INADDR_ANY);
  int rc=::bind(fd,reinterpret_cast<sockaddr*>(&a),sizeof a);::close(fd);verify(!rc,"port_busy");
 }
}
void identity(int i){
 ifstream arp("/proc/net/arp");string line;
 while(getline(arp,line)){
  istringstream row(line);string ip,hw,flags,mac,mask,dev;
  if(row>>ip>>hw>>flags>>mac>>mask>>dev && ip==ips[i]&&dev=="eno1"&&flags=="0x2"&&mac==macs[i])return;
 }
 throw runtime_error("cabinet_identity_mismatch");
}
#ifdef TRACKING
// A candidate belongs to the shared path only after both acknowledgements.
// Own the labels here. The next incoming packet may overwrite its source.
struct MotionFact {
 char state[16]{},reason[48]{};
 int pause=0,segment=0;
 unsigned restrictions=0;
 bool can_resume=false,human_required=false;
 double scale=0,requested=0,progress=0;
 NS zone_age_ms=-1,target_age_ms=-1,supervisor_age_ms=-1;
};
#endif
struct Sample{
 NS begin=0,end=0,frame=0; int polls=0,repeats=0,crossed=0;
 NS genStart=0,genEnd=0;
 NS due=0,lo=0,hi=0,send=0,done=0;
#ifdef TRACKING
 NS syncReady=0,syncPeer=0,syncReturn=0,skewNs=-1;
 NS pairedHost=0,firstSeen=0,pairedFirstSeen=0;
 int checkedFrames=0;
 bool reused=false;
 MotionFact motion{};
 int steady_count=-1;
 unsigned steady_mask=0;
 bool paired_commit=false;
 int preReads=0,preMissed=0;
 const char* feedbackGapKind="none";
 Tick pairedCtrl{};
#endif
 int pre=missing,stat=missing,post=missing,rc=missing;
 Tick a{},b{}; EDGState st{}; Q cmd{};
 // Host CLOCK_MONOTONIC nanoseconds. prevCtrl alone uses the cabinet clock.
 NS readEnter=0,readReady=0,lastPoll=0,readDecision=0,anchorFrame=0;
 Tick prevCtrl{};
 const char* readStage="not_started";
};
Q vec(const double* values){Q q{};copy_n(values,6,q.begin());return q;}
