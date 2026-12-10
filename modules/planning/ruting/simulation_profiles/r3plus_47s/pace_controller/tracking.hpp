#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace pharmacy {
// Slots contain the last four applied yaw rates, oldest first, at 50 ms intervals.
struct ForwardYaw {
  std::array<double,4> pending{};
  double step(double measured, double command, double dt) {
    const double target = .905 * pending.front();
    std::rotate(pending.begin(), pending.begin()+1, pending.end());
    pending.back() = command;
    return measured + (-std::expm1(-dt/.33)) * (target-measured);
  }
};

template<class Section>
double projected_progress(const Section &s, double previous, double x, double y) {
  const auto first = static_cast<std::size_t>(previous);
  double best = 1e30, result = previous;
  for (auto j=first; j+1<s.size() && j<first+9; ++j) {
    const double dx=s[j+1].x-s[j].x, dy=s[j+1].y-s[j].y;
    const double length2=dx*dx+dy*dy;
    if (length2<1e-12) continue;
    const double t=std::clamp(((x-s[j].x)*dx+(y-s[j].y)*dy)/length2,0.,1.);
    const double error=std::hypot(x-s[j].x-t*dx,y-s[j].y-t*dy);
    if (error < best) {
      best=error;
      result=std::max(previous,j+t);
    }
  }
  return result;
}
}
