#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <future>
#include <set>
#include <thread>
#include <unordered_set>
#include <vector>
#include <gtest/gtest.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/environment.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/kinematics/joint_group.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt/contact_manager_pool.hpp>
#include <trajopt_common/collision_types.h>

using namespace trajopt;
using namespace tesseract::environment;
using namespace tesseract::collision;
using namespace tesseract::common;

// Collision margin of the test config (m); any positive value, the tests compare exact sums.
static const double TEST_MARGIN = 0.2;
// Margin buffer added on top of the margin for the check (m).
static const double TEST_MARGIN_BUFFER = 0.05;
// Threads calling get() at once: more than one, so threads contend for the pool.
static const std::size_t NUM_THREADS = 8;

class ContactManagerPoolTest : public testing::Test
{
public:
  Environment::Ptr env_ = std::make_shared<Environment>();
  std::vector<LinkId> active_link_ids_;
  trajopt_common::TrajOptCollisionConfig config_{ TEST_MARGIN, 1.0 };

  void SetUp() override
  {
    const std::filesystem::path urdf_file(std::string(TRAJOPT_DATA_DIR) + "/spherebot.urdf");
    const std::filesystem::path srdf_file(std::string(TRAJOPT_DATA_DIR) + "/spherebot.srdf");
    const ResourceLocator::Ptr locator = std::make_shared<GeneralResourceLocator>();
    ASSERT_TRUE(env_->init(urdf_file, srdf_file, locator));
    active_link_ids_ = env_->getJointGroup("manipulator")->getActiveLinkIds();
    config_.collision_margin_buffer = TEST_MARGIN_BUFFER;
  }
};

TEST_F(ContactManagerPoolTest, same_thread_same_manager)  // NOLINT
{
  auto pool = DiscreteContactManagerPool::create(*env_, active_link_ids_, config_);
  EXPECT_EQ(pool->numManagers(), 1U);  // the prototype
  DiscreteContactManager& a = pool->get();
  DiscreteContactManager& b = pool->get();
  EXPECT_EQ(&a, &b);
  EXPECT_EQ(pool->numManagers(), 2U);
}

template <typename PoolT>
void checkOneManagerPerThread(const typename PoolT::Ptr& pool)
{
  // The gate opens once every thread exists: a thread that exits frees its id for the next one to start, which would
  // then get the same manager.
  std::promise<void> gate;
  const std::shared_future<void> start = gate.get_future().share();
  std::vector<const void*> managers(NUM_THREADS, nullptr);
  std::vector<std::thread> threads;
  for (std::size_t t = 0; t < NUM_THREADS; ++t)
  {
    threads.emplace_back([&managers, &pool, start, t]() {
      start.wait();
      managers[t] = &pool->get();
    });
  }
  gate.set_value();
  for (auto& thread : threads)
    thread.join();

  EXPECT_EQ(std::set<const void*>(managers.begin(), managers.end()).size(), NUM_THREADS);
  EXPECT_EQ(pool->numManagers(), NUM_THREADS + 1);
}

TEST_F(ContactManagerPoolTest, one_manager_per_thread_discrete)  // NOLINT
{
  checkOneManagerPerThread<DiscreteContactManagerPool>(
      DiscreteContactManagerPool::create(*env_, active_link_ids_, config_));
}

TEST_F(ContactManagerPoolTest, one_manager_per_thread_continuous)  // NOLINT
{
  config_.collision_check_config.type = CollisionEvaluatorType::CONTINUOUS;
  checkOneManagerPerThread<ContinuousContactManagerPool>(
      ContinuousContactManagerPool::create(*env_, active_link_ids_, config_));
}

TEST_F(ContactManagerPoolTest, margin_data_before_buffer)  // NOLINT
{
  auto pool = DiscreteContactManagerPool::create(*env_, active_link_ids_, config_);
  EXPECT_EQ(pool->getCollisionMarginData().getMaxCollisionMargin(), TEST_MARGIN);
  EXPECT_EQ(pool->get().getCollisionMarginData().getMaxCollisionMargin(), TEST_MARGIN + TEST_MARGIN_BUFFER);
}

TEST_F(ContactManagerPoolTest, null_prototype_throws)  // NOLINT
{
  EXPECT_THROW(DiscreteContactManagerPool(nullptr, CollisionMarginData{}), std::invalid_argument);    // NOLINT
  EXPECT_THROW(ContinuousContactManagerPool(nullptr, CollisionMarginData{}), std::invalid_argument);  // NOLINT
}

TEST_F(ContactManagerPoolTest, configured_like_upstream)  // NOLINT
{
  auto pool = DiscreteContactManagerPool::create(*env_, active_link_ids_, config_);
  const std::unordered_set<LinkId> expected(active_link_ids_.begin(), active_link_ids_.end());
  EXPECT_EQ(pool->get().getActiveCollisionObjects(), expected);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
