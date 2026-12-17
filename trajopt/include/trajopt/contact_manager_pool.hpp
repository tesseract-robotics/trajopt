#pragma once
#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <memory>
#include <vector>

#include <tesseract/collision/fwd.h>
#include <tesseract/collision/per_thread_contact_manager.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/common/types.h>
#include <tesseract/environment/fwd.h>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_common/collision_types.h>

namespace trajopt
{
/**
 * @brief The contact managers shared by all collision evaluators of one collision term.
 *
 * Each evaluator used to clone the environment's contact manager, so a term over N timesteps held N full manager
 * clones for the whole solve. Every evaluation sets the transforms of all links it moves before its contact test, so
 * evaluators with the same configuration can share a manager as long as no two threads use it at once.
 *
 * The pool configures one prototype from the term's collision config and holds it in a
 * tesseract::collision::PerThreadContactManager, which hands each calling thread its own clone, created on that
 * thread's first call to get(). The managers alive are therefore the prototype plus one per thread that evaluated the
 * term, independent of the number of timesteps.
 */
template <typename ManagerT>
class ContactManagerPool
{
public:
  using Ptr = std::shared_ptr<ContactManagerPool<ManagerT>>;
  using ConstPtr = std::shared_ptr<const ContactManagerPool<ManagerT>>;

  /**
   * @brief Clone the environment's contact manager and configure it as the pool's prototype
   * @param env The environment, whose contact manager is cloned now: the pool sees the environment as of this call
   * @param active_link_ids The links to set active
   * @param collision_config The contact manager config to apply and the margin buffer to add
   */
  static Ptr create(const tesseract::environment::Environment& env,
                    const std::vector<tesseract::common::LinkId>& active_link_ids,
                    const trajopt_common::TrajOptCollisionConfig& collision_config);

  /**
   * @brief Take ownership of a configured prototype
   * @param prototype The manager every thread's manager is cloned from
   * @param margin_data The collision margin data of the prototype before any margin buffer was added
   * @throws std::invalid_argument if prototype is null
   */
  ContactManagerPool(std::unique_ptr<const ManagerT> prototype, tesseract::common::CollisionMarginData margin_data);

  /** @brief The calling thread's manager, cloned from the prototype on that thread's first call. Thread safe. */
  ManagerT& get() const;

  /** @brief The collision margin data after applying the config, before adding the margin buffer */
  const tesseract::common::CollisionMarginData& getCollisionMarginData() const;

  /** @brief The number of managers this pool holds: the prototype plus one per thread that called get() */
  std::size_t numManagers() const;

private:
  tesseract::common::CollisionMarginData margin_data_;
  tesseract::collision::PerThreadContactManager<ManagerT> contact_managers_;
};

using DiscreteContactManagerPool = ContactManagerPool<tesseract::collision::DiscreteContactManager>;
using ContinuousContactManagerPool = ContactManagerPool<tesseract::collision::ContinuousContactManager>;
}  // namespace trajopt
