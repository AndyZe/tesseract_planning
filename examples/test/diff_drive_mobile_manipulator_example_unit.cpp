#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/examples/diff_drive_mobile_manipulator_example.h>
#include <filesystem>
#include <tesseract/environment/environment.h>
#include <tesseract/common/resource_locator.h>

using namespace tesseract::examples;
using namespace tesseract::common;
using namespace tesseract::environment;

namespace
{
std::shared_ptr<Environment> makeEnvironment()
{
  auto locator = std::make_shared<GeneralResourceLocator>();
  std::filesystem::path urdf_path =
      locator->locateResource("package://tesseract/support/urdf/diff_drive_iiwa.urdf")->getFilePath();
  std::filesystem::path srdf_path =
      locator->locateResource("package://tesseract/support/urdf/diff_drive_iiwa.srdf")->getFilePath();
  auto env = std::make_shared<Environment>();
  if (!env->init(urdf_path, srdf_path, locator))
    return nullptr;
  return env;
}
}  // namespace

TEST(TesseractExamples, DiffDriveMobileManipulatorCppExampleUnit)  // NOLINT
{
  auto env = makeEnvironment();
  ASSERT_TRUE(env != nullptr);

  // run() succeeds only if the base drives within the limits
  DiffDriveMobileManipulatorExample example(env, nullptr, false);
  EXPECT_TRUE(example.run());
  EXPECT_LT(example.getMetrics().slip_speed, 1e-3);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
