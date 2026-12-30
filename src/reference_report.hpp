#pragma once
#include "reference.hpp"
#include <ostream>

namespace test1224 {
// Exit-time report only. Keep a rejected first sample distinct from a second
// sample that was never taken. No new RPC, retry or change to qualification.
inline void report_reference(std::ostream& out, const Reference& ref) {
    out << "ref_limit_deg=" << lock_deg << "\nref_limit_mm=" << trackcfg::reference_mm << '\n';
    for (std::size_t i=0; i<ref.reads.size(); ++i) {
        const auto& r=ref.reads[i];
        if (r.rcActual!=0 || r.rcJoint!=0 || r.actualLo<=0 || r.jointHi<r.actualLo) continue;
        const std::string key="ref"+std::to_string(i+1)+"_";
        out << key << "tcp_mm=" << tcp_limits::length(tcp_limits::sub(
            tcp_limits::fk(r.actual).p,tcp_limits::fk(r.joint).p)) << '\n';
        out << key << "rpc_ns=" << r.actualLo << ' ' << r.actualHi << ' '
            << r.jointLo << ' ' << r.jointHi << '\n';
        out << key << "actual_rad=";
        for (double q:r.actual) out << q << ' ';
        out << '\n' << key << "joint_rad=";
        for (double q:r.joint) out << q << ' ';
        unsigned mask=0;
        out << '\n' << key << "delta_deg=";
        for (std::size_t j=0; j<r.actual.size(); ++j) {
            out << (r.actual[j]-r.joint[j])/rad << ' ';
            if (!near(r.actual[j],r.joint[j],lock_deg*rad)) mask |= 1u<<j;
        }
        out << '\n' << key << "over_mask=" << mask << '\n';
        out << key << "over_axes=";
        if (!mask) out << "none";
        for (std::size_t j=0; j<r.actual.size(); ++j)
            if (mask & (1u<<j)) out << 'J' << j+1 << ' ';
        out << '\n';
    }
}
} // namespace test1224
