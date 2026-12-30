// Offline only. Exercise the real rejection and its report without linking an SDK.
#include "reference_report.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace test1224;

int main() {
    const Q q{-1.31, 2.12, 1.83, .52, -.82, 1.14};
    for (int index:{0,1}) {
        Reference ref{};
        ref.reads[0]={ms,2*ms,3*ms,4*ms,0,0,q,q};
        if (index) ref.reads[1]={304*ms,305*ms,306*ms,307*ms,0,0,q,q};
        auto& sample=ref.reads[index];
        sample.actual[5] += .8*lock_deg*rad;
        sample.validate();
        sample.actual[5] = q[5] + 1.1*lock_deg*rad;
        if (index) sample.actual[0] -= 1.2*lock_deg*rad;
        try {
            sample.validate();
            return 1;
        } catch (const std::runtime_error& error) {
            verify(std::string(error.what())=="reference_actual_mismatch","unexpected rejection");
        }
        std::ostringstream out;
        out << std::setprecision(17);
        report_reference(out,ref);
        const auto s=out.str();
        verify(!ref.qualified && s.find("ref1_actual_rad=")!=std::string::npos,"missing first read");
        if (!index) {
            verify(s.find("ref1_over_axes=J6 ")!=std::string::npos &&
                   s.find("ref2_")==std::string::npos,"invented second read");
        } else {
            verify(s.find("ref1_over_mask=0\n")!=std::string::npos &&
                   s.find("ref2_over_axes=J1 J6 ")!=std::string::npos &&
                   s.find("ref2_over_mask=33\n")!=std::string::npos,"bad second read");
        }
        std::cout << s << '\n';
    }
}
