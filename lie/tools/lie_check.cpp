// lie_check — the step-6 acceptance numbers as JSON (ROADMAP step-6).
//
// For the 10,000 rotation vectors of samples.hpp, per group (general,
// near_0, near_pi) and overall, the largest:
//   log_exp      |Log(Exp(phi)) - phi|                 (acceptance < 1e-9)
//   exp_vs_sophus |Exp(phi) - Sophus::SO3d::exp(phi)|_F
//   log_vs_sophus |Log(R) - Sophus log(R)|               (acceptance: the same)
//   jr_rel       |Jr - Jr_numeric|_F / |Jr_numeric|_F   (acceptance < 1e-6)
//   jl_rel       the same for the left Jacobian
// and for SE(3) twists [t; phi] (t uniform in a 20 m cube):
//   se3_log_exp, se3_exp_vs_series (long-double power series of hat(xi)),
//   se3_exp_vs_sophus, se3_log_vs_sophus, se3_jr_rel, se3_jl_rel.
//   nonfinite    how many of those values were NaN or inf (any one fails the test)
// Usage: lie_check   (prints one JSON object; exit 0)
#include <cmath>
#include <cstdio>
#include <map>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include <string>

#include "learn_slam/lie.hpp"
#include "samples.hpp"

using namespace learn_slam;
namespace ck = learn_slam::check;

int main() {
  const auto rot = ck::rotation_vectors();
  const auto tr = ck::translations(rot.size());
  const char* keys[] = {"log_exp", "exp_vs_sophus", "log_vs_sophus", "jr_rel", "jl_rel",
                        "se3_log_exp", "se3_exp_vs_series", "se3_exp_vs_sophus", "se3_log_vs_sophus", "se3_jr_rel", "se3_jl_rel"};
  std::map<std::string, std::map<std::string, double>> worst;
  std::map<std::string, int> count;
  std::map<std::string, int> nonfinite;
  auto put = [&](const std::string& g, const char* k, double v) {
    for (const std::string& gg : {g, std::string("all")}) {
      double& w = worst[gg][k];
      // a NaN compares false with everything: count it, and let it win (self-review)
      if (!std::isfinite(v)) ++nonfinite[gg];
      if (std::isnan(v) || (!std::isnan(w) && v > w)) w = v;   // a NaN stays
    }
  };
  for (size_t i = 0; i < rot.size(); ++i) {
    const auto& s = rot[i];
    ++count[s.group];
    ++count["all"];
    const Mat3 R = so3::Exp(s.phi);
    put(s.group, "log_exp", (so3::Log(R) - s.phi).norm());
    put(s.group, "exp_vs_sophus", (R - Sophus::SO3d::exp(s.phi).matrix()).norm());
    put(s.group, "log_vs_sophus", (so3::Log(R) - Sophus::SO3d::fitToSO3(R).log()).norm());
    put(s.group, "jr_rel", ck::rel(so3::Jr(s.phi), ck::numeric_jr_so3(s.phi)));
    put(s.group, "jl_rel", ck::rel(so3::Jl(s.phi), ck::numeric_jl_so3(s.phi)));
    Vec6 xi;
    xi << tr[i], s.phi;
    const Mat4 T = se3::Exp(xi);
    const Sophus::SE3d Ts(Sophus::SO3d::fitToSO3(T.topLeftCorner<3, 3>()), T.topRightCorner<3, 1>());
    put(s.group, "se3_log_exp", (se3::Log(T) - xi).norm());
    put(s.group, "se3_exp_vs_series", (T - ck::expm_series(se3::hat(xi))).norm());
    put(s.group, "se3_exp_vs_sophus", (T - Sophus::SE3d::exp(xi).matrix()).norm());
    put(s.group, "se3_log_vs_sophus", (se3::Log(T) - Ts.log()).norm());
    put(s.group, "se3_jr_rel", ck::rel(se3::Jr(xi), ck::numeric_jr_se3(xi)));
    put(s.group, "se3_jl_rel", ck::rel(se3::Jl(xi), ck::numeric_jl_se3(xi)));
  }
  std::printf("{\n");
  bool first_g = true;
  for (const char* g : {"all", "general", "near_0", "near_pi"}) {
    std::printf("%s \"%s\": {\"n\": %d, \"nonfinite\": %d", first_g ? "" : ",\n", g, count[g], nonfinite[g]);
    for (const char* k : keys) {
      const double v = worst[g][k];
      // NaN / Infinity as Python's json module reads them (not valid strict JSON)
      if (std::isnan(v)) std::printf(", \"%s\": NaN", k);
      else if (std::isinf(v)) std::printf(", \"%s\": Infinity", k);
      else std::printf(", \"%s\": %.3e", k, v);
    }
    std::printf("}");
    first_g = false;
  }
  std::printf("\n}\n");
  return 0;
}
