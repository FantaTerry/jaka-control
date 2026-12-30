#pragma once
#include "bridge.hpp"
#include <atomic>
#include <climits>
#include <new>
#include <sys/mman.h>
#include <type_traits>
#ifdef __linux__
#include <linux/futex.h>
#include <sys/syscall.h>
#endif

namespace site {
// Allocated before fork. Only the two workers map this anonymous region.
template<class T> struct Shared {
    T* p;
    template<class... A> explicit Shared(A&&... args){
        void* mem=mmap(nullptr,sizeof(T),PROT_READ|PROT_WRITE,MAP_SHARED|MAP_ANONYMOUS,-1,0);
        verify(mem!=MAP_FAILED,"pair_shared_memory");
        p=new(mem) T{std::forward<A>(args)...};
    }
    Shared(const Shared&)=delete;
    Shared& operator=(const Shared&)=delete;
    ~Shared(){munmap(p,sizeof(T));}
    T& operator*(){return *p;}
};

// One writer, one reader. Every publication is followed by a handshake in
// the opposite direction before its next write (position -> decision ->
// ready -> sent -> next position/decision). No queue or SDK object is shared.
template<class T> struct alignas(64) Publication {
    static_assert(std::is_trivially_copyable_v<T> && std::atomic<int>::is_always_lock_free);
    static_assert(sizeof(std::atomic<int>)==4);
    std::atomic<int> seq{0};
    T payload{};
    void publish(Slot i,const T& x,NS limit){
        check();
        verify(i>=0&&i<INT_MAX,"peer_slot");
        const int next=int(i)+1;
        const int before=seq.load(std::memory_order_relaxed);
        verify(before==i||before==-next,"peer_phase");
        verify(mono()<=limit,"peer_timeout");
        payload=x;
        const int prior=seq.exchange(next,std::memory_order_release);
#ifdef __linux__
        if(prior<0)verify(syscall(SYS_futex,&seq,FUTEX_WAKE,1,nullptr,nullptr,0)>=0,"peer_wake");
#else
        (void)prior;
#endif
    }
    template<class Guard=NoBarrier>
    T take(Slot i,NS limit,Guard guard={}){
        verify(i>=0&&i<INT_MAX,"peer_slot");
        const int next=int(i)+1;
#ifdef __linux__
        const NS spin=mono()+trackcfg::sync_fast_us*1000LL;
#endif
        for(;;){
            check();guard();
            int seen=seq.load(std::memory_order_acquire);
            const NS now=mono();
            verify(now<=limit,"peer_timeout");
            if(seen==next)return payload;
            verify(seen==i||seen==-next,"peer_phase");
#ifdef __linux__
            if(now<spin)continue;
            // Mark a sleeper before waiting. A publication in between will
            // change the expected value and make FUTEX_WAIT return EAGAIN.
            if(seen==i&&!seq.compare_exchange_strong(seen,-next))continue;
            // Only the long startup lock supplies a control guard. Slot
            // rendezvous keep their single absolute deadline.
            const NS wake=std::is_same_v<Guard,NoBarrier>?limit:std::min(limit,now+ms);
            const timespec end{time_t(wake/1000000000),long(wake%1000000000)};
            const auto rc=syscall(SYS_futex,&seq,FUTEX_WAIT_BITSET,-next,&end,nullptr,FUTEX_BITSET_MATCH_ANY);
            if(rc<0)verify(errno==EINTR||errno==EAGAIN||errno==ETIMEDOUT,"peer_wait");
#endif
        }
    }
};
} // namespace site
