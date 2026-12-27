// Spec for imu (step-10): EuRoC readers, strapdown integration, and
// preintegration in both of GTSAM's rotation schemes, against GTSAM 4.3
// (gtsam::ManifoldPreintegration and gtsam::PreintegratedImuMeasurements,
// which in this build is TangentPreintegration) and against re-integration
// by finite differences (the bias Jacobians). Written first.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cstdio>
#include <fstream>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/ManifoldPreintegration.h>
#include <random>

#include "learn_slam/imu.hpp"

using namespace learn_slam::imu;

namespace {
// a smooth random IMU signal: 1 s at 200 Hz (the EuRoC rate), rotating up to
// ~1 rad/s and accelerating up to ~3 m/s^2 on top of gravity
struct Signal {
  std::vector<Vec3> gyro, acc;
  std::vector<double> dt;
};
Signal signal(int n, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  Vec3 fw[3], fa[3];
  for (int k = 0; k < 3; ++k) fw[k] = Vec3(u(rng), u(rng), u(rng)), fa[k] = Vec3(u(rng), u(rng), u(rng));
  Signal s;
  for (int i = 0; i < n; ++i) {
    const double t = 0.005 * i;
    Vec3 w = Vec3::Zero(), a = Vec3(0, 0, 9.81);
    for (int k = 0; k < 3; ++k) w += 0.4 * fw[k] * std::sin((k + 1) * 2.1 * t + k), a += fa[k] * std::cos((k + 1) * 1.7 * t);
    s.gyro.push_back(w + Vec3(0.02, -0.01, 0.015));
    s.acc.push_back(a);
    s.dt.push_back(0.005 + 1e-5 * u(rng));  // EuRoC's spacing is not exactly constant
  }
  return s;
}
std::shared_ptr<gtsam::PreintegrationParams> params() {
  auto p = gtsam::PreintegrationParams::MakeSharedU(9.81);
  p->setGyroscopeCovariance(1e-6 * Mat3::Identity());
  p->setAccelerometerCovariance(1e-4 * Mat3::Identity());
  p->setIntegrationCovariance(1e-8 * Mat3::Identity());
  return p;
}
const Bias kBias{Vec3(0.01, -0.02, 0.005), Vec3(0.05, 0.02, -0.03)};
gtsam::imuBias::ConstantBias gb(const Bias& b) { return gtsam::imuBias::ConstantBias(b.a, b.g); }
double maxabs(const Eigen::MatrixXd& m) { return m.cwiseAbs().maxCoeff(); }
std::string write(const std::string& name, const std::string& text) {
  const std::string p = ::testing::TempDir() + name;
  std::ofstream(p) << text;
  return p;
}
}  // namespace

TEST(Io, ReadImu) {
  const auto s = read_imu(write("imu.csv",
                                "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n"
                                "1403636579758555392,-0.0991,0.1473,0.0272,8.1477,-0.3759,-2.4026\n"
                                "1403636579763555584,1,2,3,4,5,6\n"));
  ASSERT_EQ(s.size(), 2u);
  EXPECT_EQ(s[0].t, 1403636579758555392LL);
  EXPECT_DOUBLE_EQ(s[0].gyro.y(), 0.1473);
  EXPECT_DOUBLE_EQ(s[1].acc.z(), 6.0);
}

TEST(Io, ReadImuRejectsBadInput) {
  EXPECT_THROW(read_imu(write("bad1.csv", "1,2,3\n")), std::runtime_error);
  EXPECT_THROW(read_imu(write("bad2.csv", "2,0,0,0,0,0,0\n1,0,0,0,0,0,0\n")), std::runtime_error);
  EXPECT_THROW(read_imu(::testing::TempDir() + "no_such.csv"), std::runtime_error);
  // self-review: a stamp that is not a whole number of ns is refused, not
  // truncated to its integer prefix
  EXPECT_THROW(read_imu(write("bad3.csv", "1.4036e18,0,0,0,0,0,0\n")), std::runtime_error);
  EXPECT_THROW(read_imu(write("bad4.csv", "1403636579758555392.0,0,0,0,0,0,0\n")), std::runtime_error);
}

TEST(Io, ReadGroundTruth) {
  const auto g = read_groundtruth(write("gt.csv",
                                        "#t,p,q,v,bw,ba\n"
                                        "100,1,2,3,0.5,0.5,0.5,0.5,0.1,0.2,0.3,0.01,0.02,0.03,0.4,0.5,0.6\n"));
  ASSERT_EQ(g.size(), 1u);
  EXPECT_EQ(g[0].t, 100);
  EXPECT_DOUBLE_EQ(g[0].p.z(), 3.0);
  EXPECT_DOUBLE_EQ(g[0].v.x(), 0.1);
  EXPECT_DOUBLE_EQ(g[0].bg.y(), 0.02);
  EXPECT_DOUBLE_EQ(g[0].ba.z(), 0.6);
  // q = (0.5, 0.5, 0.5, 0.5): a rotation of 120 degrees about (1, 1, 1)
  const Mat3 R = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5).toRotationMatrix();
  EXPECT_LT((g[0].R - R).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(Io, InterpolateGroundTruth) {
  std::vector<State> g(2);
  g[0].t = 0, g[1].t = 10;
  g[1].p = Vec3(1, 2, 3), g[1].v = Vec3(2, 0, 0), g[1].bg = Vec3(0.1, 0, 0);
  g[1].R = Eigen::AngleAxisd(0.4, Vec3::UnitZ()).toRotationMatrix();
  const State x = interpolate(g, 5);
  EXPECT_EQ(x.t, 5);
  EXPECT_LT((x.p - Vec3(0.5, 1, 1.5)).norm(), 1e-12);
  EXPECT_LT((x.v - Vec3(1, 0, 0)).norm(), 1e-12);
  EXPECT_NEAR(x.bg.x(), 0.05, 1e-12);
  EXPECT_LT(rotation_error_deg(x.R, Eigen::AngleAxisd(0.2, Vec3::UnitZ()).toRotationMatrix()), 1e-9);
  EXPECT_LT((interpolate(g, 10).p - g[1].p).norm(), 1e-12);
  EXPECT_THROW(interpolate(g, 11), std::out_of_range);
  EXPECT_THROW(interpolate(g, -1), std::out_of_range);
}

TEST(Strapdown, StandingStillStaysStill) {
  std::vector<Sample> s(201);
  for (int i = 0; i <= 200; ++i) s[i].t = 5'000'000LL * i, s[i].acc = Vec3(0, 0, 9.81);
  State x0;
  x0.p = Vec3(1, 2, 3);
  const auto xs = integrate(x0, s, 0, 200, Bias{});
  ASSERT_EQ(xs.size(), 200u);
  EXPECT_EQ(xs.back().t, s[200].t);
  EXPECT_LT((xs.back().p - x0.p).norm(), 1e-12);
  EXPECT_LT(xs.back().v.norm(), 1e-12);
}

TEST(Strapdown, ConstantRateIsExactAndBiasIsRemoved) {
  // spin at 0.5 rad/s about z for 2 s; the gyro reads 0.5 + b_g
  std::vector<Sample> s(401);
  const Bias b{Vec3(0.01, 0.02, 0.03), Vec3(0.1, 0, 0)};
  for (int i = 0; i <= 400; ++i) s[i].t = 5'000'000LL * i, s[i].gyro = Vec3(0, 0, 0.5) + b.g, s[i].acc = Vec3(0, 0, 9.81) + b.a;
  const auto xs = integrate(State{}, s, 0, 400, b);
  ASSERT_EQ(xs.size(), 400u);
  const Mat3 R = Eigen::AngleAxisd(1.0, Vec3::UnitZ()).toRotationMatrix();
  EXPECT_LT(rotation_error_deg(xs.back().R, R), 1e-9);
  EXPECT_LT(xs.back().p.norm(), 1e-12);
}

TEST(Strapdown, FirstIntervalStartsAtTheGivenTime) {
  std::vector<Sample> s(3);
  for (int i = 0; i < 3; ++i) s[i].t = 10'000'000LL * i, s[i].acc = Vec3(1, 0, 9.81);
  State x0;
  x0.t = 5'000'000;  // half way through the first interval
  const auto xs = integrate(x0, s, 0, 2, Bias{});
  ASSERT_EQ(xs.size(), 2u);
  // 15 ms at 1 m/s^2 along x
  EXPECT_NEAR(xs.back().v.x(), 0.015, 1e-12);
  EXPECT_NEAR(xs.back().p.x(), 0.5 * 0.015 * 0.015, 1e-12);
  State late;
  late.t = 20'000'000;
  EXPECT_THROW(integrate(late, s, 0, 2, Bias{}), std::invalid_argument);
}

TEST(Preint, ManifoldMatchesGtsam) {
  const Signal s = signal(200, 1);
  Preintegration mine(Scheme::Manifold, kBias);
  gtsam::ManifoldPreintegration ref(params(), gb(kBias));
  for (size_t i = 0; i < s.dt.size(); ++i) mine.add(s.gyro[i], s.acc[i], s.dt[i]), ref.integrateMeasurement(s.acc[i], s.gyro[i], s.dt[i]);
  EXPECT_NEAR(mine.dt(), ref.deltaTij(), 1e-15);
  EXPECT_LT(maxabs(mine.dR() - ref.deltaRij().matrix()), 1e-12);
  EXPECT_LT(maxabs(mine.dv() - ref.deltaVij()), 1e-12);
  EXPECT_LT(maxabs(mine.dp() - ref.deltaPij()), 1e-12);
  EXPECT_LT(maxabs(mine.dR_dbg() - ref.delRdelBiasOmega()), 1e-12);
  EXPECT_LT(maxabs(mine.dv_dbg() - ref.delVdelBiasOmega()), 1e-12);
  EXPECT_LT(maxabs(mine.dv_dba() - ref.delVdelBiasAcc()), 1e-12);
  EXPECT_LT(maxabs(mine.dp_dbg() - ref.delPdelBiasOmega()), 1e-12);
  EXPECT_LT(maxabs(mine.dp_dba() - ref.delPdelBiasAcc()), 1e-12);
}

TEST(Preint, TangentMatchesGtsamPreintegratedImuMeasurements) {
  const Signal s = signal(200, 2);
  Preintegration mine(Scheme::Tangent, kBias);
  gtsam::PreintegratedImuMeasurements ref(params(), gb(kBias));  // TangentPreintegration in this build
  for (size_t i = 0; i < s.dt.size(); ++i) mine.add(s.gyro[i], s.acc[i], s.dt[i]), ref.integrateMeasurement(s.acc[i], s.gyro[i], s.dt[i]);
  EXPECT_LT(maxabs(mine.dR() - ref.deltaRij().matrix()), 1e-12);
  EXPECT_LT(maxabs(mine.dv() - ref.deltaVij()), 1e-12);
  EXPECT_LT(maxabs(mine.dp() - ref.deltaPij()), 1e-12);
  // GTSAM orders the tangent state (theta, p, v)
  const auto& Hg = ref.preintegrated_H_biasOmega();
  const auto& Ha = ref.preintegrated_H_biasAcc();
  EXPECT_LT(maxabs(mine.dR_dbg() - Hg.topRows<3>()), 1e-12);
  EXPECT_LT(maxabs(mine.dp_dbg() - Hg.middleRows<3>(3)), 1e-12);
  EXPECT_LT(maxabs(mine.dv_dbg() - Hg.bottomRows<3>()), 1e-12);
  EXPECT_LT(maxabs(Ha.topRows<3>()), 1e-15);
  EXPECT_LT(maxabs(mine.dp_dba() - Ha.middleRows<3>(3)), 1e-12);
  EXPECT_LT(maxabs(mine.dv_dba() - Ha.bottomRows<3>()), 1e-12);
}

TEST(Preint, BiasCorrectionMatchesGtsam) {
  const Signal s = signal(200, 3);
  const Bias nb{kBias.g + Vec3(0.01, 0, -0.004), kBias.a + Vec3(-0.02, 0.03, 0.01)};
  for (Scheme sc : {Scheme::Manifold, Scheme::Tangent}) {
    Preintegration mine(sc, kBias);
    gtsam::ManifoldPreintegration rm(params(), gb(kBias));
    gtsam::PreintegratedImuMeasurements rt(params(), gb(kBias));
    for (size_t i = 0; i < s.dt.size(); ++i) {
      mine.add(s.gyro[i], s.acc[i], s.dt[i]);
      rm.integrateMeasurement(s.acc[i], s.gyro[i], s.dt[i]);
      rt.integrateMeasurement(s.acc[i], s.gyro[i], s.dt[i]);
    }
    const gtsam::Vector9 x = sc == Scheme::Manifold ? rm.biasCorrectedDelta(gb(nb)) : rt.biasCorrectedDelta(gb(nb));
    const Preintegration::Delta d = mine.corrected(nb);
    EXPECT_LT(maxabs(d.R - gtsam::Rot3::Expmap(x.head<3>()).matrix()), 1e-12) << scheme_name(sc);
    EXPECT_LT(maxabs(d.p - x.segment<3>(3)), 1e-12) << scheme_name(sc);
    EXPECT_LT(maxabs(d.v - x.tail<3>()), 1e-12) << scheme_name(sc);
  }
}

TEST(Preint, BiasJacobiansMatchReintegration) {
  // third-party reference: integrate again with b_g + h e_k, b_a + h e_k
  const Signal s = signal(200, 4);
  auto run = [&](Scheme sc, const Bias& b) {
    Preintegration p(sc, b);
    for (size_t i = 0; i < s.dt.size(); ++i) p.add(s.gyro[i], s.acc[i], s.dt[i]);
    return p;
  };
  for (Scheme sc : {Scheme::Manifold, Scheme::Tangent}) {
    const Preintegration p0 = run(sc, kBias);
    ASSERT_GT(p0.dv_dba().norm(), 0.1);  // nonzero: a stub's zeros would match any zeros
    const double h = 1e-6;
    for (int k = 0; k < 3; ++k) {
      Bias bg = kBias, ba = kBias;
      bg.g(k) += h, ba.a(k) += h;
      const Preintegration pg = run(sc, bg), pa = run(sc, ba);
      // rotation: right perturbation for Manifold, theta for Tangent (theta =
      // Log(dR) while |theta| < pi, which holds for this 1 s signal)
      const Eigen::AngleAxisd rd(p0.dR().transpose() * pg.dR());
      const Eigen::AngleAxisd a0(p0.dR()), ag(pg.dR());
      const Vec3 dr = sc == Scheme::Manifold ? Vec3(rd.angle() * rd.axis() / h)
                                             : Vec3((ag.angle() * ag.axis() - a0.angle() * a0.axis()) / h);
      EXPECT_LT((dr - p0.dR_dbg().col(k)).norm(), 1e-5) << scheme_name(sc) << k;
      EXPECT_LT(((pg.dv() - p0.dv()) / h - p0.dv_dbg().col(k)).norm(), 1e-5) << scheme_name(sc) << k;
      EXPECT_LT(((pg.dp() - p0.dp()) / h - p0.dp_dbg().col(k)).norm(), 1e-5) << scheme_name(sc) << k;
      EXPECT_LT(((pa.dv() - p0.dv()) / h - p0.dv_dba().col(k)).norm(), 1e-6) << scheme_name(sc) << k;
      EXPECT_LT(((pa.dp() - p0.dp()) / h - p0.dp_dba().col(k)).norm(), 1e-6) << scheme_name(sc) << k;
    }
  }
}

TEST(Preint, PredictEqualsStrapdown) {
  // the preintegrated deltas, applied to x_i, give the strapdown state
  const Signal s = signal(200, 5);
  std::vector<Sample> samples(s.dt.size() + 1);
  std::int64_t t = 1'000'000'000;
  for (size_t i = 0; i <= s.dt.size(); ++i) {
    samples[i].t = t;
    if (i < s.dt.size()) samples[i].gyro = s.gyro[i], samples[i].acc = s.acc[i], t += std::llround(s.dt[i] * 1e9);
  }
  State x0;
  x0.t = samples[0].t;
  x0.R = Eigen::AngleAxisd(0.7, Vec3(1, 2, 3).normalized()).toRotationMatrix();
  x0.v = Vec3(0.3, -0.2, 0.1), x0.p = Vec3(4, 5, 6);
  const auto xs = integrate(x0, samples, 0, s.dt.size(), kBias);
  ASSERT_EQ(xs.size(), s.dt.size());
  Preintegration p(Scheme::Manifold, kBias);
  for (size_t i = 0; i < s.dt.size(); ++i) p.add(s.gyro[i], s.acc[i], (samples[i + 1].t - samples[i].t) * 1e-9);
  const State xj = p.predict(x0);
  EXPECT_LT(rotation_error_deg(xj.R, xs.back().R), 1e-9);
  EXPECT_LT((xj.v - xs.back().v).norm(), 1e-10);
  EXPECT_LT((xj.p - xs.back().p).norm(), 1e-10);
  EXPECT_NEAR(p.dt(), (samples.back().t - samples.front().t) * 1e-9, 1e-12);
}

TEST(Preint, SchemesAgreeForAFixedAxis) {
  // rotation about one fixed axis: Jr(theta)^-1 w = w, both schemes exact
  Preintegration m(Scheme::Manifold, Bias{}), t(Scheme::Tangent, Bias{});
  for (int i = 0; i < 200; ++i) m.add(Vec3(0, 0.8, 0), Vec3(1, 0, 9.81), 0.005), t.add(Vec3(0, 0.8, 0), Vec3(1, 0, 9.81), 0.005);
  ASSERT_NEAR(m.dt(), 1.0, 1e-12);
  EXPECT_LT(rotation_error_deg(m.dR(), Eigen::AngleAxisd(0.8, Vec3::UnitY()).toRotationMatrix()), 1e-9);
  EXPECT_GE(rotation_error_deg(m.dR(), Mat3::Identity()), 0.0);
  EXPECT_LT(rotation_error_deg(t.dR(), m.dR()), 1e-9);
  EXPECT_LT((t.dp() - m.dp()).norm(), 1e-12);
}

TEST(Preint, TangentRefusesAnAngleBeyondPi) {
  // self-review: Jr(theta)^-1 is singular at |theta| = 2 pi and theta is
  // never wrapped; past pi the Tangent scheme stops rather than drift into it
  Preintegration t(Scheme::Tangent, Bias{}), m(Scheme::Manifold, Bias{});
  bool threw = false;
  for (int i = 0; i < 800 && !threw; ++i) {  // 4 s at 1 rad/s
    m.add(Vec3(0, 0, 1), Vec3(0, 0, 9.81), 0.005);
    try {
      t.add(Vec3(0, 0, 1), Vec3(0, 0, 9.81), 0.005);
    } catch (const std::domain_error&) {
      threw = true;
      EXPECT_GT(m.dt(), M_PI - 0.01);
      EXPECT_LT(m.dt(), M_PI + 0.01);
    }
  }
  EXPECT_TRUE(threw);
  EXPECT_TRUE(m.dR().allFinite());
}

TEST(Preint, NamesAndErrors) {
  EXPECT_STREQ(scheme_name(Scheme::Manifold), "manifold");
  EXPECT_STREQ(scheme_name(Scheme::Tangent), "tangent");
  EXPECT_NEAR(rotation_error_deg(Eigen::AngleAxisd(0.1, Vec3::UnitX()).toRotationMatrix(), Mat3::Identity()), 0.1 * 180 / M_PI, 1e-9);
  Preintegration p(Scheme::Manifold, Bias{});
  EXPECT_THROW(p.add(Vec3::Zero(), Vec3::Zero(), 0.0), std::invalid_argument);
}
