// Spec for two_view (step-9): the synthetic degenerate scenes. The textbook's
// prediction (Hartley & Zisserman 11.9 and 13): with pure rotation the
// essential matrix has no translation to find and a homography explains
// everything; with a planar scene the 8-point system loses rank while the
// homography still works. Written first; two expectations were then changed
// by what was measured (seeds 1-50, docs/baseline.md step-9):
// - the homography's transfer error carries the noise of both images
//   (0.5 px per axis each: ~1.0 px RMS), so the bound is 1.5 px, not 1;
// - the 5-point solver on the plane picks the wrong one of the two
//   plane-induced solutions in 48 of 50 seeds: it is not a working model there.
#include <gtest/gtest.h>

#include "learn_slam/two_view.hpp"

using namespace learn_slam::vision;

namespace {
Camera cam() {
  Camera c;
  c.fx = 458, c.fy = 457, c.cx = 367, c.cy = 248;
  return c;
}
}  // namespace

TEST(Degeneracy, NamesTheScenes) {
  EXPECT_STREQ(scene_name(Scene::General), "general");
  EXPECT_STREQ(scene_name(Scene::PureRotation), "pure_rotation");
  EXPECT_STREQ(scene_name(Scene::Planar), "planar");
}

TEST(Degeneracy, GeneralSceneEveryModelExceptTheHomographyWorks) {
  const Degeneracy d = degeneracy(Scene::General, 200, 0.5, 1, cam());
  EXPECT_EQ(d.points, 200);
  EXPECT_LT(d.essential5.rotation_error_deg, 0.5);
  EXPECT_LT(d.essential5.direction_error_deg, 3.0);
  EXPECT_LT(d.eight.rotation_error_deg, 0.5);
  EXPECT_LT(d.eight.direction_error_deg, 3.0);
  EXPECT_GT(d.homography_rms_px, 2.0);  // depth varies: one homography cannot map every point
}

TEST(Degeneracy, PureRotationOnlyTheHomographyIsRight) {
  const Degeneracy d = degeneracy(Scene::PureRotation, 200, 0.5, 1, cam());
  EXPECT_LT(d.homography_rms_px, 1.5);
  EXPECT_LT(d.homography_rotation_error_deg, 0.2);
  // the translation is 0: its direction cannot be estimated, whatever E gives
  EXPECT_TRUE(std::isnan(d.essential5.direction_error_deg));
  EXPECT_TRUE(std::isnan(d.eight.direction_error_deg));
}

TEST(Degeneracy, PlanarSceneBreaksTheEightPointAlgorithm) {
  const Degeneracy d = degeneracy(Scene::Planar, 200, 0.5, 1, cam());
  const Degeneracy g = degeneracy(Scene::General, 200, 0.5, 1, cam());
  EXPECT_LT(d.homography_rms_px, 1.5);
  // the homography, decomposed and filtered by visibility, has the motion
  EXPECT_GE(d.homography_candidates, 1);
  EXPECT_LT(d.homography_decomp_rotation_error_deg, 1.0);
  EXPECT_LT(d.homography_decomp_direction_error_deg, 5.0);
  // the 8-point system has a 3-dimensional (near-)null space: its 7th
  // singular value falls to the noise level of the 9th, far below the
  // general scene's 7th
  EXPECT_LT(d.eight_singular_values(6), 0.5 * g.eight_singular_values(6));
  EXPECT_LT(d.eight_singular_values(6), 3 * d.eight_singular_values(8));
  EXPECT_GT(std::max(d.eight.rotation_error_deg, d.eight.direction_error_deg), 5.0);
  // measured: the 5-point solution is the wrong one of the plane's two
  EXPECT_GT(std::max(d.essential5.rotation_error_deg, d.essential5.direction_error_deg), 5.0);
}

TEST(Degeneracy, NoiseFreeScenesDoNotThrow) {
  // self-review: with exact data a solver may return no model; degeneracy()
  // records that as a failure instead of throwing
  for (Scene s : {Scene::General, Scene::PureRotation, Scene::Planar})
    for (std::uint32_t seed = 1; seed <= 5; ++seed) EXPECT_NO_THROW(degeneracy(s, 200, 0.0, seed, cam()));
  EXPECT_LT(degeneracy(Scene::PureRotation, 200, 0.0, 1, cam()).homography_rotation_error_deg, 1e-6);
}
