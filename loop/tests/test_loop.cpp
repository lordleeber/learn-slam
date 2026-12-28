// Spec for loop (step-14): the vocabulary, the geometric check, the loop
// detector on a rendered path that comes back to its start (and one that
// never does), the pose graph, the frame correction, the map file and
// relocalisation. Written first, against the stub.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cstdio>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>
#include <random>

#include "learn_slam/loop.hpp"

using namespace learn_slam;
using namespace learn_slam::loop;
using Vec3 = Eigen::Vector3d;

namespace {
// a textured plane z = Z0 (as vo/tests/test_vo.cpp), 16 m x 16 m, the texture from a seed
struct Scene {
  cv::Mat texture;
  double Z0 = 4.0;
  explicit Scene(int seed) {
    texture = cv::Mat(4096, 4096, CV_8U);
    cv::RNG rng(seed);
    rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(texture, texture, cv::Size(0, 0), 2.0);
    cv::normalize(texture, texture, 0, 255, cv::NORM_MINMAX);
  }
  cv::Mat render(const Eigen::Isometry3d& T_c_w, double f, double cx, double cy, int w, int h) const {
    Eigen::Matrix3d K;
    K << f, 0, cx, 0, f, cy, 0, 0, 1;
    const Eigen::Matrix3d R = T_c_w.rotation();
    Eigen::Matrix3d M;
    M.col(0) = R.col(0), M.col(1) = R.col(1), M.col(2) = R.col(2) * Z0 + T_c_w.translation();
    Eigen::Matrix3d A;  // 1 px = 4 mm, centred at x = y = 0
    A << 250, 0, 2048, 0, 250, 2048, 0, 0, 1;
    const Eigen::Matrix3d H = K * M * A.inverse();
    cv::Mat Hc, out;
    cv::eigen2cv(H, Hc);
    cv::warpPerspective(texture, out, Hc, cv::Size(w, h), cv::INTER_LINEAR, cv::BORDER_CONSTANT, 0);
    return out;
  }
};
constexpr double kF = 400, kCx = 320, kCy = 240, kB = 0.11;
constexpr int kW = 640, kH = 480;
vo::StereoRig rig() { return vo::rectified_rig(kF, kCx, kCy, kB, kW, kH); }
vo::StereoFeatures orb_at(const Scene& s, const Eigen::Isometry3d& T_w_c) {
  const Eigen::Isometry3d T_c_w = T_w_c.inverse();
  Eigen::Isometry3d T_r_c = Eigen::Isometry3d::Identity();
  T_r_c.translation() = Vec3(-kB, 0, 0);
  const cv::Mat l = s.render(T_c_w, kF, kCx, kCy, kW, kH), r = s.render(T_r_c * T_c_w, kF, kCx, kCy, kW, kH);
  return vo::stereo_points(vo::Frontend::Orb, l, r, rig(), vo::Options());
}
Eigen::Isometry3d pose(double x, double y, double yaw_deg = 0) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw_deg * M_PI / 180, Vec3::UnitZ()).toRotationMatrix();
  T.translation() = Vec3(x, y, 0);
  return T;
}
double rot_deg(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle() * 180 / M_PI;
}
const Vocabulary& voc() {
  static const std::shared_ptr<const Vocabulary> v = load_vocabulary(LOOP_VOCAB);  // about 10 s, once
  return *v;
}
std::shared_ptr<const Vocabulary> voc_ptr() {
  static const std::shared_ptr<const Vocabulary> v = load_vocabulary(LOOP_VOCAB);
  return v;
}
}  // namespace

TEST(Vocabulary, LoadsOrbSlamsVocabularyAndScoresViews) {
  EXPECT_GT(vocabulary_size(voc()), 100000u);
  EXPECT_THROW(load_vocabulary("/nonexistent/ORBvoc.txt"), std::exception);
  const Scene a(1), b(2);
  const Keyframe k0 = make_keyframe(voc(), orb_at(a, pose(0, 0)), 0, 0, pose(0, 0));
  const Keyframe k1 = make_keyframe(voc(), orb_at(a, pose(0.1, 0.05, 2)), 1, 1, pose(0.1, 0.05, 2));
  const Keyframe kx = make_keyframe(voc(), orb_at(b, pose(0, 0)), 2, 2, pose(0, 0));
  ASSERT_GT(k0.px.size(), 200u);
  EXPECT_EQ(k0.px.size(), k0.X_c.size());
  EXPECT_EQ(k0.desc.rows, static_cast<int>(k0.px.size()));
  ASSERT_TRUE(k0.bow);
  EXPECT_NEAR(bow_score(voc(), k0, k0), 1.0, 1e-9);
  EXPECT_GT(bow_score(voc(), k0, k1), 2 * bow_score(voc(), k0, kx));  // the same place scores well above another one
}

TEST(Verify, RecoversTheRelativePoseAndRefusesAnotherPlace) {
  const Scene a(1), b(2);
  const Eigen::Isometry3d Tc = pose(0, 0), Tq = pose(0.3, -0.2, 8);
  const Keyframe c = make_keyframe(voc(), orb_at(a, Tc), 0, 0, Tc);
  const Keyframe q = make_keyframe(voc(), orb_at(a, Tq), 1, 1, Tq);
  const Verification v = verify(q, c, rig(), Options());
  ASSERT_TRUE(v.ok) << v.matches << " matches, " << v.inliers << " inliers";
  EXPECT_GE(v.inliers, Options().min_inliers);
  const Eigen::Isometry3d truth = Tc.inverse() * Tq;
  EXPECT_LT((v.T_c_q.translation() - truth.translation()).norm(), 0.01);
  EXPECT_LT(rot_deg(v.T_c_q, truth), 0.2);
  const Keyframe x = make_keyframe(voc(), orb_at(b, Tq), 2, 2, Tq);
  EXPECT_FALSE(verify(x, c, rig(), Options()).ok);
}

TEST(Verify, BothWaysMustAgree) {
  // review of the first MH_01 batch: a wrong stereo depth in the candidate
  // (here every point 15% too far, as far points with a fraction of a pixel
  // of disparity error are) still gives a PnP with many inliers, but a pose
  // 15% off; the same matches the other way, onto the query's points, do not
  const Scene a(1);
  const Eigen::Isometry3d Tc = pose(0, 0), Tq = pose(1.0, -0.3, 6);
  Keyframe c = make_keyframe(voc(), orb_at(a, Tc), 0, 0, Tc);
  const Keyframe q = make_keyframe(voc(), orb_at(a, Tq), 1, 1, Tq);
  ASSERT_TRUE(verify(q, c, rig(), Options()).ok);
  for (auto& X : c.X_c) X *= 1.15;
  Options off;
  off.mutual_trans_m = 0;
  const Verification one_way = verify(q, c, rig(), off);
  ASSERT_TRUE(one_way.ok) << one_way.inliers;
  const Eigen::Isometry3d truth = Tc.inverse() * Tq;
  EXPECT_GT((one_way.T_c_q.translation() - truth.translation()).norm(), 0.1);  // wrong, and it would pass alone
  const Verification both = verify(q, c, rig(), Options());
  EXPECT_FALSE(both.ok);
  EXPECT_TRUE(both.mutual_failed);
}

namespace {
// keyframes along a path, one per second; returns the accepted loops
std::vector<Loop> run_path(const Scene& s, const std::vector<Eigen::Isometry3d>& path, LoopDetector* d) {
  std::vector<Loop> loops;
  for (size_t k = 0; k < path.size(); ++k) {
    auto l = d->process(make_keyframe(voc(), orb_at(s, path[k]), static_cast<int>(k),
                                      static_cast<std::int64_t>(k) * 1000000000LL, path[k]));
    if (l) loops.push_back(*l);
  }
  return loops;
}
}  // namespace

TEST(Verify, LeavesOpenCvsRandomStateAlone) {
  // review: cv::setRNGSeed(0) in every check reset the thread's cv::theRNG(),
  // so any later random draw depended on how many checks had run
  const Scene a(1);
  const Eigen::Isometry3d Tc = pose(0, 0), Tq = pose(1.0, -0.3, 6);
  const Keyframe c = make_keyframe(voc(), orb_at(a, Tc), 0, 0, Tc);
  const Keyframe q = make_keyframe(voc(), orb_at(a, Tq), 1, 1, Tq);
  cv::theRNG().state = 12345;
  ASSERT_TRUE(verify(q, c, rig(), Options()).ok);
  EXPECT_EQ(cv::theRNG().state, 12345u);
}

TEST(LoopDetector, FindsTheReturnToTheStartWithTheRightPose) {
  const Scene s(1);
  std::vector<Eigen::Isometry3d> path;  // 3 m out along x and back, 0.25 m per keyframe
  for (int k = 0; k <= 12; ++k) path.push_back(pose(0.25 * k, 0, 0));
  for (int k = 11; k >= 0; --k) path.push_back(pose(0.25 * k, 0.1, 5));
  Options o;
  o.min_gap_s = 8;
  LoopDetector d(voc_ptr(), rig(), o);
  const std::vector<Loop> loops = run_path(s, path, &d);
  EXPECT_EQ(d.keyframes().size(), path.size());
  ASSERT_GE(loops.size(), 1u);
  for (const Loop& l : loops) {
    EXPECT_LT(l.match, l.query);
    EXPECT_GE(static_cast<double>(l.t_query - l.t_match) * 1e-9, o.min_gap_s);
    const Eigen::Isometry3d truth = path[l.match].inverse() * path[l.query];
    EXPECT_LT((l.T_match_query.translation() - truth.translation()).norm(), 0.02) << l.query << " -> " << l.match;
    EXPECT_LT(rot_deg(l.T_match_query, truth), 0.5) << l.query << " -> " << l.match;
    EXPECT_GE(l.inliers, o.min_inliers);
  }
  EXPECT_GT(d.verified, 0);
}

TEST(LoopDetector, FindsNoLoopOnAPathThatNeverComesBack) {
  const Scene s(1);
  // 14 m straight, 1 m per keyframe: a view covers 6.4 m x 4.8 m of the plane,
  // so the keyframes 8 s (8 m) back never share a point with the query
  std::vector<Eigen::Isometry3d> path;
  for (int k = 0; k <= 14; ++k) path.push_back(pose(-7 + 1.0 * k, 0.5, 0));
  Options o;
  o.min_gap_s = 8;
  LoopDetector d(voc_ptr(), rig(), o);
  EXPECT_TRUE(run_path(s, path, &d).empty());
}

TEST(LoopDetector, NeedsConsecutiveAgreement) {
  const Scene s(1);
  // 1 m per keyframe out to 7 m, then only the last keyframe comes back to the
  // start: one query cannot be consistent with consistency 2
  std::vector<Eigen::Isometry3d> path;
  for (int k = 0; k <= 8; ++k) path.push_back(pose(-1 + 1.0 * k, 0, 0));
  path.push_back(pose(-1, 0.05, 3));
  Options o;
  o.min_gap_s = 8;
  LoopDetector d(voc_ptr(), rig(), o);
  EXPECT_TRUE(run_path(s, path, &d).empty());
  EXPECT_GE(d.inconsistent, 1);
  o.consistency = 1;
  LoopDetector d1(voc_ptr(), rig(), o);
  EXPECT_EQ(run_path(s, path, &d1).size(), 1u);
}

namespace {
// a square, 10 m a side, 40 keyframes; odometry with a yaw drift of 0.3 deg per step
void square(std::vector<Eigen::Isometry3d>* truth, std::vector<Eigen::Isometry3d>* odom) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity(), D = T;
  truth->push_back(T), odom->push_back(D);
  for (int k = 1; k <= 40; ++k) {
    Eigen::Isometry3d step = Eigen::Isometry3d::Identity();
    step.translation() = Vec3(1, 0, 0);
    if (k % 10 == 0) step.linear() = Eigen::AngleAxisd(M_PI / 2, Vec3::UnitZ()).toRotationMatrix();
    Eigen::Isometry3d drift = step;
    drift.linear() = drift.linear() * Eigen::AngleAxisd(0.3 * M_PI / 180, Vec3::UnitZ()).toRotationMatrix();
    T = T * step, D = D * drift;
    truth->push_back(T), odom->push_back(D);
  }
}
}  // namespace

TEST(PoseGraph, ALoopEdgeTakesOutTheDrift) {
  std::vector<Eigen::Isometry3d> truth, odom;
  square(&truth, &odom);
  const GraphResult none = optimize_pose_graph(odom, {});
  for (size_t k = 0; k < odom.size(); ++k) EXPECT_LT((none.T_w_c[k].matrix() - odom[k].matrix()).norm(), 1e-6);
  Loop l;  // the last keyframe sees the first one, measured exactly
  l.query = 40, l.match = 0, l.T_match_query = truth[0].inverse() * truth[40];
  const double before = (odom[40].translation() - truth[40].translation()).norm();
  ASSERT_GT(before, 0.5);
  const GraphResult r = optimize_pose_graph(odom, {l});
  ASSERT_EQ(r.T_w_c.size(), odom.size());
  EXPECT_LT((r.T_w_c[0].matrix() - odom[0].matrix()).norm(), 1e-9);  // the first keyframe is fixed
  EXPECT_LT((r.T_w_c[40].translation() - truth[40].translation()).norm(), 0.1 * before);
  double worst_before = 0, worst_after = 0;
  for (size_t k = 0; k < truth.size(); ++k) {
    worst_before = std::max(worst_before, (odom[k].translation() - truth[k].translation()).norm());
    worst_after = std::max(worst_after, (r.T_w_c[k].translation() - truth[k].translation()).norm());
  }
  EXPECT_LT(worst_after, 0.5 * worst_before);
  EXPECT_LT(r.final_error, r.initial_error);
}

TEST(PoseGraph, RefusesALoopOutsideTheGraph) {
  std::vector<Eigen::Isometry3d> truth, odom;
  square(&truth, &odom);
  Loop l;
  l.query = 41, l.match = 0;
  EXPECT_THROW(optimize_pose_graph(odom, {l}), std::invalid_argument);
}

TEST(CorrectFrames, EveryFrameMovesWithItsKeyframe) {
  const std::vector<Eigen::Isometry3d> kf_old{pose(0, 0), pose(1, 0)}, kf_new{pose(0, 0), pose(1, 0.5, 10)};
  const std::vector<Eigen::Isometry3d> frames{pose(0, 0), pose(0.5, 0), pose(1, 0), pose(1.5, 0.1, 3)};
  const std::vector<int> of{0, 0, 1, 1};
  const auto out = correct_frames(frames, of, kf_old, kf_new);
  ASSERT_EQ(out.size(), frames.size());
  for (size_t i = 0; i < frames.size(); ++i) {
    const Eigen::Isometry3d want = kf_new[of[i]] * kf_old[of[i]].inverse() * frames[i];
    EXPECT_LT((out[i].matrix() - want.matrix()).norm(), 1e-12) << i;
  }
  EXPECT_LT((out[2].matrix() - kf_new[1].matrix()).norm(), 1e-12);
  EXPECT_THROW(correct_frames(frames, {0, 0, 2, 1}, kf_old, kf_new), std::invalid_argument);
}

TEST(Map, SavesLoadsAndRelocalises) {
  const Scene s(1), other(3);
  std::vector<Keyframe> kfs;
  for (int k = 0; k < 8; ++k) {
    const Eigen::Isometry3d T = pose(0.4 * k, 0.2 * (k % 2), 0);
    kfs.push_back(make_keyframe(voc(), orb_at(s, T), k, k * 1000000000LL, T));
  }
  const std::string path = ::testing::TempDir() + "/loop_map.bin";
  save_map(path, kfs);
  const std::vector<Keyframe> m = load_map(path, voc());
  ASSERT_EQ(m.size(), kfs.size());
  for (size_t k = 0; k < m.size(); ++k) {
    EXPECT_EQ(m[k].t, kfs[k].t);
    EXPECT_LT((m[k].T_w_c.matrix() - kfs[k].T_w_c.matrix()).norm(), 1e-12);
    EXPECT_EQ(m[k].px.size(), kfs[k].px.size());
    EXPECT_EQ(cv::norm(m[k].desc, kfs[k].desc, cv::NORM_HAMMING), 0);
    EXPECT_NEAR(bow_score(voc(), m[k], kfs[k]), 1.0, 1e-9);
  }
  // a view between two map keyframes, turned a little: found, pose to 2 cm
  const Eigen::Isometry3d Tq = pose(1.0, 0.1, 6);
  const Keyframe q = make_keyframe(voc(), orb_at(s, Tq), 0, 0, Eigen::Isometry3d::Identity());
  const Relocalisation r = relocalise(voc(), m, q, rig());
  ASSERT_TRUE(r.ok) << r.inliers;
  EXPECT_LT((r.T_w_c.translation() - Tq.translation()).norm(), 0.02);
  EXPECT_LT(rot_deg(r.T_w_c, Tq), 0.3);
  const Keyframe x = make_keyframe(voc(), orb_at(other, Tq), 0, 0, Eigen::Isometry3d::Identity());
  EXPECT_FALSE(relocalise(voc(), m, x, rig()).ok);
  std::FILE* f = std::fopen(path.c_str(), "wb");
  std::fputs("not a map", f);
  std::fclose(f);
  EXPECT_THROW(load_map(path, voc()), std::exception);
}

TEST(Map, RelocalisationMustAgreeBothWays) {
  // review: relocalise() took a one-way PnP, so a map keyframe with wrong
  // depths (every point 15% too far) gave a confident pose 15% off
  const Scene s(1);
  const Eigen::Isometry3d Tc = pose(0, 0), Tq = pose(1.0, -0.3, 6);
  Keyframe c = make_keyframe(voc(), orb_at(s, Tc), 0, 0, Tc);
  for (auto& X : c.X_c) X *= 1.15;
  const std::vector<Keyframe> m{c};
  const Keyframe q = make_keyframe(voc(), orb_at(s, Tq), 0, 0, Eigen::Isometry3d::Identity());
  Options off;
  off.mutual_trans_m = 0;
  const Relocalisation one_way = relocalise(voc(), m, q, rig(), off);
  ASSERT_TRUE(one_way.ok) << one_way.inliers;
  EXPECT_GT((one_way.T_w_c.translation() - Tq.translation()).norm(), 0.1);
  EXPECT_FALSE(relocalise(voc(), m, q, rig()).ok);
}
