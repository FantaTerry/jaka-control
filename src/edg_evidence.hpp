#pragma once
// This diagnostic is deliberately absent from any servo-capable build.
// No datagram is consumed, no socket option or device parameter is changed.
#if defined(ENABLE_SERVO_OUTPUT) || (!defined(EDG_PROBE) && !defined(TRACKING))
#error "rx evidence only belongs to EDG feedback mode 1"
#endif
#include "edg_schedule.hpp"
#ifdef __linux__
#include <sys/ioctl.h>
#include <linux/sockios.h>
#endif
namespace site {
static_assert(edg_mode==1 && (mode==Mode::Preview||mode==Mode::Shadow));
struct RxEvidence : EdgSchedule {
    struct Point {
        NS now=0,host_wall=0,udp_wall=0;
        int pending=-1;
        Tick key{};
        int rc=missing;
    };
    int fd=-1,buffer=-1;
    unsigned long long inode=0;
    long long drops=-1;
    NS due=0;
    Tick prior{};
    vector<Point> points;
    RxEvidence(){
#ifdef EDG_PROBE
        points.reserve(feedback_slots+192);
#else
        points.reserve(192);
#endif
    }
    void attach(int port)noexcept{
#ifdef __linux__
        DIR* dir=opendir("/proc/self/fd");
        if(!dir)return;
        while(const auto* entry=readdir(dir)){
            char* end=nullptr;
            const long n=strtol(entry->d_name,&end,10);
            if(*end||n<3)continue;
            sockaddr_in addr{};socklen_t len=sizeof addr;
            if(getsockname(n,reinterpret_cast<sockaddr*>(&addr),&len)||addr.sin_family!=AF_INET||
               ntohs(addr.sin_port)!=port)continue;
            int type=-1;len=sizeof type;
            if(getsockopt(n,SOL_SOCKET,SO_TYPE,&type,&len)||type!=SOCK_DGRAM)continue;
            struct stat st{};
            if(fstat(n,&st))continue;
            fd=int(n);inode=st.st_ino;
            len=sizeof buffer;
            if(getsockopt(fd,SOL_SOCKET,SO_RCVBUF,&buffer,&len))buffer=-1;
            break;
        }
        closedir(dir);
#else
        (void)port;
#endif
    }
    void sample(const Tick& key,int rc){
        if(points.size()==points.capacity())return;
        Point p;
        p.now=mono();p.host_wall=wall();p.key=key;p.rc=rc;
#ifdef __linux__
        if(fd>=0){
            if(ioctl(fd,FIONREAD,&p.pending))p.pending=-1;
            timespec ts{};
            if(!ioctl(fd,SIOCGSTAMPNS,&ts))
                p.udp_wall=NS(ts.tv_sec)*1000000000+ts.tv_nsec;
        }
#endif
        points.push_back(p);
    }
    // The failing slot has already been rejected. Only observe the next change
    // in the SDK timestamp, never feed it to a controller or extend a deadline.
    void fault(Arm& a,const string& why)noexcept{
        if(!a.edg||!due||interrupted||stop_signal||
           (why!="late_read"&&why!="no_fresh_feedback"&&why!="motion_frame_gap"&&
            why!="peer_timeout"&&why!="peer_lost"&&why!="track_pair_late"))return;
        try{
            const auto end=mono()+18*ms;
            for(int i=0;i<180 && mono()<end && !interrupted && !stop_signal;++i){
                Tick k{};int rc=a.r.edg_stat_details(k.data());
                sample(k,rc);
                if(rc||k!=prior)break;
                sleepTo(mono()+100000);
            }
        }catch(...){}
    }
    void before_close()noexcept{
#ifdef __linux__
        if(!inode||interrupted||stop_signal)return;
        try{
            ifstream in("/proc/self/net/udp");
            string line,col;
            while(getline(in,line)){
                istringstream fields(line);
                for(int i=0;i<10;++i)fields>>col;
                if(!fields||col!=to_string(inode))continue;
                while(fields>>col){}
                drops=stoll(col);break;
            }
        }catch(...){}
#endif
    }
    void save(const fs::path& dir)const {
        ofstream out;
        out.exceptions(ios::failbit|ios::badbit);
        out.open(dir/"rx.csv");
        out<<"host_ns,wall_ns,udp_wall_ns,next_datagram_bytes,ctrl_s,ctrl_ns,c,rc\n";
        for(const auto& p:points)
            out<<p.now<<','<<p.host_wall<<','<<p.udp_wall<<','<<p.pending<<','
               <<p.key[0]<<','<<p.key[1]<<','<<p.key[2]<<','<<p.rc<<'\n';
        out.close();
        out.open(dir/"rx.txt");
        describe(out);
        out<<"inode="<<inode<<"\nrcvbuf="<<buffer<<"\ndrops="<<drops
           <<"\ndue_ns="<<due<<"\nprior_s="<<prior[0]<<"\nprior_ns="<<prior[1]
           <<"\nprior_c="<<prior[2]<<'\n';
        out.close();
    }
};
} // namespace site
