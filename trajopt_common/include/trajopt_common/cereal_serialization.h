#ifndef TRAJOPT_COMMON_CEREAL_SERIALIZATION_H
#define TRAJOPT_COMMON_CEREAL_SERIALIZATION_H

#include <trajopt_common/collision_types.h>

#include <tesseract/collision/cereal_serialization.h>

#include <cereal/cereal.hpp>
#include <cereal/types/optional.hpp>
#include <cereal/types/unordered_map.hpp>
#include <cereal/types/unordered_set.hpp>
#include <cereal/types/utility.hpp>

#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <utility>

namespace trajopt_common
{
template <class Archive>
void save(Archive& ar, const CollisionCoeffData& obj)
{
  ar(cereal::make_nvp("default_collision_coeff", obj.getDefaultCollisionCoeff()));
  ar(cereal::make_nvp("lookup_table", obj.getCollisionCoeffPairData()));
  ar(cereal::make_nvp("zero_coeff", obj.getPairsWithZeroCoeff()));
}

/**
 * @brief Load through the setters, so every coefficient is validated and the zero-coefficient pairs are derived from
 * the lookup table. The archived zero-coefficient set is read only to keep the archive layout.
 * @throws std::runtime_error if a coefficient is negative or not finite; @p obj is left unchanged
 */
template <class Archive>
void load(Archive& ar, CollisionCoeffData& obj)
{
  double default_collision_coeff{ 0 };
  PairsCollisionCoeffData lookup_table;
  std::unordered_set<tesseract::common::LinkIdPair> zero_coeff;
  ar(cereal::make_nvp("default_collision_coeff", default_collision_coeff));
  ar(cereal::make_nvp("lookup_table", lookup_table));
  ar(cereal::make_nvp("zero_coeff", zero_coeff));

  CollisionCoeffData data(default_collision_coeff);
  for (const auto& [pair, coeff] : lookup_table)
    data.setCollisionCoeff(pair, coeff);
  obj = std::move(data);
}

namespace detail
{
/** @brief Whether an input archive reports the name of its next node, as cereal's JSON and XML input archives do */
template <class Archive, class = void>
struct HasNodeName : std::false_type
{
};

template <class Archive>
struct HasNodeName<Archive, std::void_t<decltype(std::declval<const Archive&>().getNodeName())>> : std::true_type
{
};
}  // namespace detail

/**
 * @brief Serialize a TrajOptCollisionConfig
 * @details smooth_max_temperature is the last field and was added after archives of this type were first written. A
 * JSON or XML archive written before it has no such node and loads with the field unset. Cereal class versioning
 * cannot be used instead: it reads a version tag that those archives do not have. Binary archives carry no node names,
 * so a binary archive must have been written with the field.
 */
template <class Archive>
void serialize(Archive& ar, TrajOptCollisionConfig& obj)
{
  ar(cereal::make_nvp("enabled", obj.enabled));
  ar(cereal::make_nvp("contact_manager_config", obj.contact_manager_config));
  ar(cereal::make_nvp("collision_check_config", obj.collision_check_config));
  ar(cereal::make_nvp("collision_coeff_data", obj.collision_coeff_data));
  ar(cereal::make_nvp("collision_margin_buffer", obj.collision_margin_buffer));
  ar(cereal::make_nvp("max_num_cnt", obj.max_num_cnt));

  constexpr const char* smooth_max_temperature_name = "smooth_max_temperature";
  if constexpr (Archive::is_loading::value && detail::HasNodeName<Archive>::value)
  {
    const char* next_name = ar.getNodeName();
    if (next_name == nullptr || std::string_view(next_name) != smooth_max_temperature_name)
    {
      obj.smooth_max_temperature.reset();
      return;
    }
  }
  ar(cereal::make_nvp(smooth_max_temperature_name, obj.smooth_max_temperature));
}

}  // namespace trajopt_common
#endif  // TRAJOPT_COMMON_CEREAL_SERIALIZATION_H
