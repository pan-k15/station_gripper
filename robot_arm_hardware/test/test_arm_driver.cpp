#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "robot_arm_hardware/arm_driver.hpp"
#include "robot_arm_hardware/mock_bus.hpp"
#include "robot_arm_hardware/template_bus.hpp"

using namespace robot_arm_hardware;  // NOLINT
using Strings = std::vector<std::string>;

namespace
{

constexpr double kRounding = 1e-9;

class Driver : public testing::Test
{
protected:
  struct Entry { double time; std::string text; };

  void SetUp() override
  {
    clock.now = [this] {return now;};
    clock.sleep = [this](Seconds s) {advance(s.count()); if (on_sleep) {on_sleep();}};
    config = load_config(ACTUATORS_YAML);
    build({0.1, 0.4, -0.6, 0.2, 0.5, 0.0});
  }

  void build(const std::vector<double> & start_position)
  {
    driver.reset();
    start = start_position;
    std::ifstream in(ARM_URDF);
    std::stringstream urdf;
    urdf << in.rdbuf();
    Strings names;
    for (const auto & j : config.joints) {names.push_back(j.name);}
    gravity = std::make_shared<GravityModel>(urdf.str(), names);
    auto g = gravity;
    bus = std::make_shared<MockBus>(
      start, [g](const auto & q, auto & t) {g->compute(q, t);}, clock);
    log.clear();
    driver = std::make_unique<ArmDriver>(
      config, bus, gravity, clock,
      [this](Level, const std::string & text) {log.push_back({time(), text});});
  }

  void advance(double s) {now += std::chrono::duration_cast<TimePoint::duration>(Seconds(s));}
  double time() const {return Seconds(now.time_since_epoch()).count();}
  double logged(const std::string & text) const
  {
    for (auto it = log.rbegin(); it != log.rend(); ++it) {
      if (it->text.find(text) != std::string::npos) {return it->time;}
    }
    ADD_FAILURE() << "not in the log: " << text;
    return -1.0;
  }
  void activate() {ASSERT_TRUE(driver->open()); ASSERT_TRUE(driver->activate());}
  /// One control cycle of 10 ms.
  bool cycle(const std::vector<double> & q)
  {
    advance(0.01);
    return driver->read() && driver->write(q, zeros);
  }
  Strings events_from(std::size_t n) const {return {bus->events().begin() + n, bus->events().end()};}

  std::vector<Entry> log;             // before driver, which still logs in its destructor
  TimePoint now{std::chrono::seconds(100)};
  Clock clock;
  std::function<void()> on_sleep;
  DriverConfig config;
  std::shared_ptr<GravityModel> gravity;
  std::shared_ptr<MockBus> bus;
  std::unique_ptr<ArmDriver> driver;
  std::vector<double> start;
  std::vector<double> zeros = std::vector<double>(6, 0.0);
};

}  // namespace

TEST_F(Driver, ReleasesTheBrakesOnlyAfterTheHoldTorque)
{
  activate();
  EXPECT_EQ(
    bus->events(), (Strings{"open", "engage joint2", "engage joint3", "drives on", "first command",
      "release joint2", "release joint3"}));
  EXPECT_GE(logged("brake joint2 released") - logged("hold torque commanded"), 0.05 - kRounding);
  EXPECT_GE(logged("active") - logged("brake joint3 released"), 0.1 - kRounding);
  for (std::size_t i = 0; i < 6; ++i) {EXPECT_NEAR(driver->position()[i], start[i], 1e-9);}
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, EngagesTheBrakesBeforeTheDrivesSwitchOff)
{
  activate();
  const auto n = bus->events().size();
  ASSERT_TRUE(driver->deactivate());
  EXPECT_EQ(events_from(n), (Strings{"engage joint2", "engage joint3", "drives off"}));
  EXPECT_GE(logged("drives off") - logged("brake joint3 engaged"), 0.1 - kRounding);
  EXPECT_TRUE(bus->violations().empty());
  // and once more
  EXPECT_TRUE(driver->activate());
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, IgnoresCommandsWhileTheBrakesAreEngaged)
{
  ASSERT_TRUE(driver->open());
  for (int i = 0; i < 100; ++i) {EXPECT_TRUE(cycle({1, 1, 1, 1, 1, 1}));}
  ASSERT_TRUE(driver->activate());
  for (std::size_t i = 0; i < 6; ++i) {EXPECT_NEAR(driver->position()[i], start[i], 1e-9);}
  ASSERT_TRUE(driver->deactivate());
  for (int i = 0; i < 100; ++i) {EXPECT_TRUE(cycle({1, 1, 1, 1, 1, 1}));}
  for (std::size_t i = 0; i < 6; ++i) {EXPECT_NEAR(driver->position()[i], start[i], 1e-9);}
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, SendsGravityAsSeparateFeedForward)
{
  config.joints[1].direction = -1;
  config.joints[1].zero_offset = 0.25;
  build(start);
  activate();
  ASSERT_TRUE(cycle(start));
  std::vector<double> torque(6);
  gravity->compute(start, torque);
  ASSERT_GT(std::abs(torque[1]), 5.0);
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & j = config.joints[i];
    EXPECT_NEAR(bus->last_command()[i].position, j.motor_position(start[i]), 1e-9);
    EXPECT_NEAR(bus->last_command()[i].torque_ff, j.motor_torque(torque[i]), 1e-9);
    EXPECT_NEAR(driver->effort()[i], torque[i], 1e-9);
  }
}

TEST_F(Driver, TracksACommandWithinTheSpeedLimit)
{
  activate();
  auto goal = start;
  goal[0] += 0.5;
  ASSERT_TRUE(cycle(goal));
  // one 10 ms step at 1.047 rad/s, plus 20 % for jitter
  EXPECT_NEAR(driver->command()[0] - start[0], 1.047198 * 0.01 * 1.2, 1e-6);
  for (int i = 0; i < 100; ++i) {ASSERT_TRUE(cycle(goal));}
  EXPECT_NEAR(driver->position()[0], goal[0], 1e-9);
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, DoesNotJumpAfterAStalledLoop)
{
  activate();
  auto goal = start;
  goal[0] += 2.0;
  advance(10.0);
  ASSERT_TRUE(driver->read());
  ASSERT_TRUE(driver->write(goal, zeros));
  EXPECT_LT(driver->command()[0] - start[0], 0.07);
}

TEST_F(Driver, StaysInsideTheLimitsAndIgnoresNan)
{
  activate();
  auto goal = start;
  goal[1] = 9.0;
  goal[0] = std::numeric_limits<double>::quiet_NaN();
  for (int i = 0; i < 400; ++i) {ASSERT_TRUE(cycle(goal));}
  EXPECT_NEAR(driver->position()[1], config.joints[1].upper, 1e-9);
  EXPECT_NEAR(driver->position()[0], start[0], 1e-9);
}

TEST_F(Driver, CommsLossEngagesTheBrakes)
{
  activate();
  ASSERT_TRUE(cycle(start));
  bus->comms_lost = true;
  const auto n = bus->events().size();
  advance(0.049);
  EXPECT_TRUE(driver->read());        // last frame 49 ms old
  EXPECT_EQ(bus->events().size(), n);
  advance(0.002);
  EXPECT_FALSE(driver->read());       // 51 ms
  EXPECT_EQ(events_from(n), (Strings{"engage joint2", "engage joint3"}));
  EXPECT_EQ(driver->state(), ArmDriver::State::fault);
  EXPECT_FALSE(driver->write(start, zeros));
  driver->finish_stop();
  EXPECT_EQ(events_from(n), (Strings{"engage joint2", "engage joint3", "drives off"}));
  EXPECT_GE(logged("drives off") - logged("FAULT: comms loss"), 0.1 - kRounding);
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, DriveFaultEngagesTheBrakesWhileMoving)
{
  activate();
  auto goal = start;
  goal[1] += 0.5;
  for (int i = 0; i < 10; ++i) {ASSERT_TRUE(cycle(goal));}
  bus->faulty_joint = 4;
  const auto n = bus->events().size();
  EXPECT_FALSE(cycle(goal));
  driver->finish_stop();
  EXPECT_EQ(events_from(n), (Strings{"engage joint2", "engage joint3", "drives off"}));
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, RejectedCommandEngagesTheBrakes)
{
  activate();
  bus->reject_writes = true;
  EXPECT_FALSE(cycle(start));
  EXPECT_EQ(bus->events().back(), "engage joint3");
}

TEST_F(Driver, KeepsTheDrivesOnWhenABrakeDoesNotEngage)
{
  activate();
  bus->reject_brakes = true;
  EXPECT_FALSE(driver->deactivate());
  driver->finish_stop();
  EXPECT_NE(bus->events().back(), "drives off");
  logged("BRAKES NOT CONFIRMED");
  EXPECT_TRUE(bus->violations().empty());
  bus->reject_brakes = false;         // lets the destructor stop cleanly
}

TEST_F(Driver, RefusesToStartWithoutGoodFeedback)
{
  ASSERT_TRUE(driver->open());
  bus->comms_lost = true;
  EXPECT_FALSE(driver->activate());
  bus->comms_lost = false;
  bus->faulty_joint = 0;
  EXPECT_FALSE(driver->activate());
  bus->faulty_joint = -1;
  const auto & e = bus->events();
  EXPECT_EQ(std::count(e.begin(), e.end(), "drives on"), 0);
  EXPECT_EQ(std::count(e.begin(), e.end(), "release joint2"), 0);
  EXPECT_TRUE(driver->activate());    // still idle, so it can start now
}

TEST_F(Driver, RefusesToStartOutsideTheLimits)
{
  auto q = start;
  q[2] = config.joints[2].upper + 0.1;
  build(q);
  ASSERT_TRUE(driver->open());
  EXPECT_FALSE(driver->activate());
  logged("Check zero_offset");
  q[2] = config.joints[2].upper + 0.02;  // within start_tolerance: starts, without a jump
  build(q);
  activate();
  ASSERT_TRUE(cycle(q));
  EXPECT_NEAR(driver->position()[2], q[2], 1e-9);
}

TEST_F(Driver, LosingCommsDuringActivationStopsSafely)
{
  on_sleep = [this] {
      if (bus->events().back() == "release joint3") {bus->comms_lost = true;}
    };
  ASSERT_TRUE(driver->open());
  EXPECT_FALSE(driver->activate());
  const auto & e = bus->events();
  ASSERT_GE(e.size(), 3u);
  EXPECT_EQ(
    Strings(e.end() - 3, e.end()), (Strings{"engage joint2", "engage joint3", "drives off"}));
  EXPECT_TRUE(bus->violations().empty());
}

TEST_F(Driver, MockLosesCommsAfterTheFirstMovement)
{
  bus->comms_loss_after = Seconds(0.5);
  activate();
  for (int i = 0; i < 200; ++i) {ASSERT_TRUE(cycle(start));}
  auto goal = start;
  goal[0] += 0.1;
  int n = 0;
  while (cycle(goal) && n < 1000) {++n;}
  EXPECT_NEAR(n * 0.01, 0.55, 0.03);  // 0.5 s, then the 50 ms watchdog
}

TEST_F(Driver, DestructorStopsAnActiveArm)
{
  activate();
  const auto n = bus->events().size();
  driver.reset();
  EXPECT_EQ(events_from(n), (Strings{"engage joint2", "engage joint3", "drives off", "close"}));
  EXPECT_TRUE(bus->violations().empty());
}

TEST(Template, RefusesToOpen)
{
  auto config = load_config(ACTUATORS_YAML);
  config.can_interface = "nocan9";
  TemplateBus bus{Clock{}};
  std::string error;
  EXPECT_FALSE(bus.open(config, error));
  EXPECT_NE(error.find("nocan9"), std::string::npos) << error;
  // without a protocol nothing may look as if it worked
  EXPECT_FALSE(bus.enable(true));
  EXPECT_FALSE(bus.set_brake(1, false));
  EXPECT_FALSE(bus.write(std::vector<ActuatorCommand>(6)));
}
