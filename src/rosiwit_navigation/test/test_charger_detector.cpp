#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "rosiwit_navigation/nav_core/charger_detector.hpp"

using namespace rosiwit_navigation::core;

namespace
{

ChargerScanPoint Sample(double x, double y, double intensity)
{
  ChargerScanPoint p;
  p.x = x;
  p.y = y;
  p.range = std::hypot(x, y);
  p.intensity = intensity;
  p.valid = true;
  return p;
}

// 在 (cx,cy) 处沿切向 (tx,ty) 放一条反光板线, 共 count 个点, 间距 step.
std::vector<ChargerScanPoint> MakePlate(double cx, double cy,
                                        double tx, double ty,
                                        int count, double step,
                                        double intensity)
{
  std::vector<ChargerScanPoint> out;
  out.reserve(static_cast<size_t>(count));
  const double half = 0.5 * static_cast<double>(count - 1);
  for (int i = 0; i < count; ++i) {
    const double s = (static_cast<double>(i) - half) * step;
    out.push_back(Sample(cx + s * tx, cy + s * ty, intensity));
  }
  return out;
}

}  // namespace

TEST(ChargerDetector, DetectsReflectorPlateMidpointAndYaw)
{
  ChargerDetector detector;
  Pose2D robot(0.0, 0.0, 0.0);
  const auto samples = MakePlate(1.2, 0.0, 0.0, 1.0, 40, 0.004, 800.0);
  const ChargerPose pose = detector.detect(samples, robot);
  ASSERT_TRUE(pose.valid);
  EXPECT_NEAR(pose.x, 1.2, 1e-6);
  EXPECT_NEAR(pose.y, 0.0, 1e-3);
  EXPECT_NEAR(pose.yaw, 0.0, 1e-6);
  EXPECT_NEAR(pose.distance, 1.2, 0.05);
  EXPECT_NEAR(pose.width,.156,1e-6);
  const std::vector<ChargerScanPoint> reverse(samples.rbegin(), samples.rend());
  EXPECT_NEAR(detector.detect(reverse,robot).yaw,0.0,1e-6);
}

TEST(ChargerDetector, RejectsLowIntensity)
{
  ChargerDetector detector;
  const auto samples = MakePlate(1.2, 0.0, 0.0, 1.0, 40, 0.004, 100.0);
  EXPECT_FALSE(detector.detect(samples, Pose2D(0.0, 0.0, 0.0)).valid);
}

TEST(ChargerDetector, RejectsTooShortCluster)
{
  ChargerDetector detector;
  const auto samples = MakePlate(1.2, 0.0, 0.0, 1.0, 10, 0.004, 800.0);
  EXPECT_FALSE(detector.detect(samples, Pose2D(0.0, 0.0, 0.0)).valid);
}

TEST(ChargerDetector, RejectsOutsideFrontAngleAndHonoursRobotYaw)
{
  ChargerDetector detector;
  const double ang = 1.0;
  const double cx = 1.2 * std::cos(ang);
  const double cy = 1.2 * std::sin(ang);
  const auto samples = MakePlate(cx, cy, -std::sin(ang), std::cos(ang),
                                 40, 0.003, 800.0);
  EXPECT_FALSE(detector.detect(samples, Pose2D(0.0, 0.0, 0.0)).valid);
  const ChargerPose rotated = detector.detect(samples, Pose2D(0.0, 0.0, 0.5));
  ASSERT_TRUE(rotated.valid);
  EXPECT_NEAR(rotated.x, cx, 1e-6);
  EXPECT_NEAR(rotated.y, cy, 1e-6);
}

TEST(ChargerDetector, AcceptsClosePileAtFinalDockingRange)
{
  ChargerDetector detector;
  // Lidar is mounted ahead of the base; at final contact the reflector is
  // only ~0.2m from the lidar. This must remain a valid charger observation.
  const auto samples = MakePlate(0.20, 0.0, 0.0, 1.0, 40, 0.002, 800.0);
  const ChargerPose pose = detector.detect(samples, Pose2D(0.0, 0.0, 0.0));
  ASSERT_TRUE(pose.valid);
  EXPECT_NEAR(pose.distance, 0.20, 0.02);
}

TEST(ChargerDetector, RejectsInvalidTooClosePoints)
{
  ChargerDetectorConfig config;
  config.min_range = 0.05;
  ChargerDetector detector(config);
  const auto samples = MakePlate(0.02, 0.0, 0.0, 1.0, 40, 0.002, 800.0);
  EXPECT_FALSE(detector.detect(samples, Pose2D(0.0, 0.0, 0.0)).valid);
}

TEST(ChargerDetector, ChoosesNearestPlate)
{
  ChargerDetector detector;
  auto samples = MakePlate(1.5, 0.0, 0.0, 1.0, 40, 0.004, 800.0);
  const auto near_plate = MakePlate(0.9, 0.0, 0.0, 1.0, 40, 0.004, 800.0);
  samples.insert(samples.end(), near_plate.begin(), near_plate.end());
  const ChargerPose pose = detector.detect(samples, Pose2D(0.0, 0.0, 0.0));
  ASSERT_TRUE(pose.valid);
  EXPECT_NEAR(pose.x, 0.9, 1e-6);
}

TEST(ChargerDetector, MissingBeamsCannotInflateReflectorLength)
{
  ChargerDetector detector;
  auto sparse = MakePlate(0.2, 0.0, 0.0, 1.0, 25, 0.001, 800.0);
  for (size_t i = 1; i < sparse.size(); i += 2) sparse[i].intensity = 0;
  EXPECT_FALSE(detector.detect(sparse, Pose2D()).valid);
  auto plate = MakePlate(0.2, 0.0, 0.0, 1.0, 25, 0.001, 800.0);
  plate[12].valid = false;
  EXPECT_TRUE(detector.detect(plate, Pose2D()).valid);
  plate[13].valid = false;
  EXPECT_FALSE(detector.detect(plate, Pose2D()).valid);
}

TEST(ChargerDetector, InvalidNearFieldCannotMaskValidPlate)
{
  ChargerDetector detector;
  auto samples = MakePlate(0.02, 0.0, 0.0, 1.0, 25, 0.001, 800.0);
  const auto valid = MakePlate(1.2, 0.0, 0.0, 1.0, 40, 0.004, 800.0);
  samples.insert(samples.end(), valid.begin(), valid.end());
  const auto target = detector.detect(samples, Pose2D());
  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.x, 1.2, 1e-6);
}

TEST(ChargerDetector, IgnoresInvalidSamples)
{
  ChargerDetector detector;
  auto samples = MakePlate(1.2, 0.0, 0.0, 1.0, 40, 0.004, 800.0);
  ChargerScanPoint invalid;
  invalid.valid = false;
  samples.insert(samples.begin(), invalid);
  const ChargerPose pose = detector.detect(samples, Pose2D(0.0, 0.0, 0.0));
  ASSERT_TRUE(pose.valid);
  EXPECT_NEAR(pose.x, 1.2, 1e-6);
}

#ifdef ROSIWIT_TEST_OWN_MAIN
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
#endif
