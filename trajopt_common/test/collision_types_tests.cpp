#include <gtest/gtest.h>
#include <array>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <trajopt_common/cereal_serialization.h>
#include <trajopt_common/collision_types.h>
#include <trajopt_common/collision_utils.h>
#include <tesseract/common/serialization.h>
#include <tesseract/common/types.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/test_suite/name_id_testing.h>

TEST(CollisionCoeffDataUnit, CollidingPairsCoexist)  // NOLINT
{
  const auto a = tesseract::common::NameIdTestAccess::create<tesseract::common::LinkId>(42, "collide_a");
  const auto b = tesseract::common::NameIdTestAccess::create<tesseract::common::LinkId>(42, "collide_b");
  const tesseract::common::LinkId x("link_x");
  trajopt_common::CollisionCoeffData data(/*default_collision_coeff=*/1.0);
  data.setCollisionCoeff(a, x, 5.0);
  data.setCollisionCoeff(b, x, 0.0);  // 0 also lands in zero_coeff_
  EXPECT_DOUBLE_EQ(data.getCollisionCoeff({ a, x }), 5.0);
  EXPECT_DOUBLE_EQ(data.getCollisionCoeff({ b, x }), 0.0);
  EXPECT_FALSE(data.hasZeroCoeff({ a, x }));
  EXPECT_TRUE(data.hasZeroCoeff({ b, x }));
}

TEST(CollisionCoeffDataUnit, RejectsInvalidCoefficients)  // NOLINT
{
  const tesseract::common::LinkId x("link_x");
  const tesseract::common::LinkId y("link_y");
  trajopt_common::CollisionCoeffData data(/*default_collision_coeff=*/1.0);
  data.setCollisionCoeff(x, y, 5.0);

  for (const double bad : { -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN() })
  {
    EXPECT_THROW(trajopt_common::CollisionCoeffData{ bad }, std::runtime_error);
    EXPECT_THROW(data.setDefaultCollisionCoeff(bad), std::runtime_error);
    EXPECT_THROW(data.setCollisionCoeff(x, y, bad), std::runtime_error);
    EXPECT_THROW(data.setCollisionCoeff({ x, y }, bad), std::runtime_error);
  }

  // A rejected value leaves the stored coefficients unchanged.
  EXPECT_DOUBLE_EQ(data.getDefaultCollisionCoeff(), 1.0);
  EXPECT_DOUBLE_EQ(data.getCollisionCoeff({ x, y }), 5.0);
  EXPECT_FALSE(data.hasZeroCoeff({ x, y }));
}

TEST(CollisionCoeffDataUnit, SerializationRejectsInvalidCoefficients)  // NOLINT
{
  const tesseract::common::LinkId x("link_x");
  const tesseract::common::LinkId y("link_y");
  const tesseract::common::LinkId z("link_z");
  trajopt_common::CollisionCoeffData data(/*default_collision_coeff=*/1.25);
  data.setCollisionCoeff(x, y, 5.5);
  data.setCollisionCoeff(x, z, 0.0);
  tesseract::common::testSerialization<trajopt_common::CollisionCoeffData>(data, "CollisionCoeffData");

  using tesseract::common::Serialization;
  const std::string archive = Serialization::toArchiveStringJSON<trajopt_common::CollisionCoeffData>(data);
  for (const std::string value : { "1.25", "5.5" })
  {
    std::string bad_archive = archive;
    const std::size_t pos = bad_archive.find(value);
    ASSERT_NE(pos, std::string::npos) << archive;
    bad_archive.insert(pos, "-");
    EXPECT_THROW(Serialization::fromArchiveStringJSON<trajopt_common::CollisionCoeffData>(bad_archive),
                 std::runtime_error);
  }
}

namespace
{
/** @brief A contact between two links, optionally reported from the other link */
tesseract::collision::ContactResult
makeContact(int shape_id0, int subshape_id0, int shape_id1, int subshape_id1, bool reversed = false)
{
  tesseract::collision::ContactResult contact;
  contact.link_ids = { tesseract::common::LinkId("link_a"), tesseract::common::LinkId("link_b") };
  contact.shape_id = { shape_id0, shape_id1 };
  contact.subshape_id = { subshape_id0, subshape_id1 };
  if (reversed)
  {
    std::swap(contact.link_ids[0], contact.link_ids[1]);
    std::swap(contact.shape_id[0], contact.shape_id[1]);
    std::swap(contact.subshape_id[0], contact.subshape_id[1]);
  }
  return contact;
}

trajopt_common::ShapePairKey
shapePairKey(int shape_id0, int subshape_id0, int shape_id1, int subshape_id1, bool reversed = false)
{
  return trajopt_common::getShapePairKey(makeContact(shape_id0, subshape_id0, shape_id1, subshape_id1, reversed));
}
}  // namespace

TEST(ShapePairKeyUnit, DistinguishesShapes)  // NOLINT
{
  // A shape without subshapes against a subshape of another shape, on either link
  EXPECT_NE(shapePairKey(0, 1, 0, -1), shapePairKey(2, -1, 0, -1));
  EXPECT_NE(shapePairKey(0, -1, 0, 1), shapePairKey(0, -1, 2, -1));

  // Neighbouring shapes with large subshape ids
  EXPECT_NE(shapePairKey(1, 135000000, 0, -1), shapePairKey(0, 135000001, 0, -1));

  // Every id takes part in the key
  const trajopt_common::ShapePairKey key = shapePairKey(1, 2, 3, 4);
  EXPECT_NE(key, shapePairKey(0, 2, 3, 4));
  EXPECT_NE(key, shapePairKey(1, 0, 3, 4));
  EXPECT_NE(key, shapePairKey(1, 2, 0, 4));
  EXPECT_NE(key, shapePairKey(1, 2, 3, 0));
}

TEST(ShapePairKeyUnit, IndependentOfReportedLinkOrder)  // NOLINT
{
  // The same shape pair, reported from either link
  EXPECT_EQ(shapePairKey(1, 2, 3, 4), shapePairKey(1, 2, 3, 4, true));

  // Mirrored shape pairs, each reported from a different link
  EXPECT_NE(shapePairKey(1, -1, 0, -1), shapePairKey(0, -1, 1, -1, true));
}

TEST(GradientResultsSetsUnit, GroupsContactsByShapePair)  // NOLINT
{
  const tesseract::common::LinkIdPair link_pair(tesseract::common::LinkId("link_a"),
                                                tesseract::common::LinkId("link_b"));

  tesseract::collision::ContactResultVector contacts;
  // One shape pair, reported from either link
  contacts.push_back(makeContact(1, 2, 3, 4));
  contacts.push_back(makeContact(1, 2, 3, 4, true));
  // Its mirror, reported from the other link
  contacts.push_back(makeContact(3, 4, 1, 2, true));
  // A subshape of one shape and another shape without subshapes
  contacts.push_back(makeContact(0, 1, 0, -1));
  contacts.push_back(makeContact(2, -1, 0, -1));

  // Tag each gradient result with the index of its contact
  for (std::size_t i = 0; i < contacts.size(); ++i)
    contacts[i].distance = static_cast<double>(i);

  std::vector<trajopt_common::GradientResultsSet> sets;
  trajopt_common::appendGradientResultsSets(
      sets,
      link_pair,
      contacts,
      /*coeff=*/5.0,
      /*is_continuous=*/true,
      [](trajopt_common::GradientResults& grad, const tesseract::collision::ContactResult& contact) {
        grad.error = contact.distance;
      });

  std::map<trajopt_common::ShapePairKey, std::vector<double>> members;
  for (const auto& set : sets)
  {
    EXPECT_EQ(set.key, link_pair);
    EXPECT_DOUBLE_EQ(set.coeff, 5.0);
    EXPECT_TRUE(set.is_continuous);
    EXPECT_TRUE(members.find(set.shape_key) == members.end());
    for (const auto& result : set.results)
      members[set.shape_key].push_back(result.error);
  }

  ASSERT_EQ(sets.size(), 4);
  EXPECT_EQ(members.at(trajopt_common::getShapePairKey(contacts[0])), (std::vector<double>{ 0, 1 }));
  EXPECT_EQ(members.at(trajopt_common::getShapePairKey(contacts[2])), (std::vector<double>{ 2 }));
  EXPECT_EQ(members.at(trajopt_common::getShapePairKey(contacts[3])), (std::vector<double>{ 3 }));
  EXPECT_EQ(members.at(trajopt_common::getShapePairKey(contacts[4])), (std::vector<double>{ 4 }));
}

namespace
{
using CCType = tesseract::collision::ContinuousCollisionType;

/** @brief Contact margin passed to the filter, in metres */
constexpr double MARGIN{ 0.025 };
/** @brief Contact margin buffer passed to the filter, in metres */
constexpr double MARGIN_BUFFER{ 0.01 };
/** @brief Distance step past margin + buffer, in metres: the smallest gap the filter must reject */
constexpr double DISTANCE_STEP{ 1e-6 };

constexpr std::array<CCType, 4> ALL_CC_TYPES{ CCType::CCType_None,
                                              CCType::CCType_Time0,
                                              CCType::CCType_Time1,
                                              CCType::CCType_Between };

/** @brief Whether removeInvalidContactResults keeps a single contact with the given types and distance */
bool keeps(CCType cc_type0, CCType cc_type1, bool var0_fixed, bool var1_fixed, double distance = 0.0)
{
  tesseract::collision::ContactResult contact;
  contact.distance = distance;
  contact.cc_type = { cc_type0, cc_type1 };
  tesseract::collision::ContactResultVector contacts{ contact };
  trajopt_common::removeInvalidContactResults(contacts, MARGIN, MARGIN_BUFFER, var0_fixed, var1_fixed);
  return !contacts.empty();
}

/** @brief Check a contact is kept, or removed, whichever link reports which type */
void expectKept(CCType a, CCType b, bool var0_fixed, bool var1_fixed, bool kept)
{
  EXPECT_EQ(keeps(a, b, var0_fixed, var1_fixed), kept)
      << "cc_type {" << static_cast<int>(a) << ", " << static_cast<int>(b) << "}";
  EXPECT_EQ(keeps(b, a, var0_fixed, var1_fixed), kept)
      << "cc_type {" << static_cast<int>(b) << ", " << static_cast<int>(a) << "}";
}

/** @brief Check a contact just past margin + buffer is removed whatever its types */
void expectRemovedBeyondMargin(bool var0_fixed, bool var1_fixed)
{
  const double beyond = MARGIN + MARGIN_BUFFER + DISTANCE_STEP;
  for (const CCType a : ALL_CC_TYPES)
  {
    for (const CCType b : ALL_CC_TYPES)
    {
      EXPECT_FALSE(keeps(a, b, var0_fixed, var1_fixed, beyond))
          << "cc_type {" << static_cast<int>(a) << ", " << static_cast<int>(b) << "}";
    }
  }
}
}  // namespace

/**
 * @brief At a fixed start a contact is removed only if neither link moves away from the start state.
 * A link typed Between or Time1 still has a gradient, so the contact stays even if the other link is at Time0.
 */
TEST(RemoveInvalidContactResults, MixedCastTypesAtFixedStart)  // NOLINT
{
  constexpr bool var0_fixed{ true };
  constexpr bool var1_fixed{ false };

  expectKept(CCType::CCType_Time0, CCType::CCType_Between, var0_fixed, var1_fixed, true);
  expectKept(CCType::CCType_Time0, CCType::CCType_Time1, var0_fixed, var1_fixed, true);
  expectKept(CCType::CCType_Between, CCType::CCType_None, var0_fixed, var1_fixed, true);

  expectKept(CCType::CCType_Time0, CCType::CCType_Time0, var0_fixed, var1_fixed, false);
  expectKept(CCType::CCType_Time0, CCType::CCType_None, var0_fixed, var1_fixed, false);

  expectRemovedBeyondMargin(var0_fixed, var1_fixed);
}

/** @brief The mirror of MixedCastTypesAtFixedStart: at a fixed end, Time1 takes the place of Time0 */
TEST(RemoveInvalidContactResults, MixedCastTypesAtFixedEnd)  // NOLINT
{
  constexpr bool var0_fixed{ false };
  constexpr bool var1_fixed{ true };

  expectKept(CCType::CCType_Time1, CCType::CCType_Between, var0_fixed, var1_fixed, true);
  expectKept(CCType::CCType_Time1, CCType::CCType_Time0, var0_fixed, var1_fixed, true);
  expectKept(CCType::CCType_Between, CCType::CCType_None, var0_fixed, var1_fixed, true);

  expectKept(CCType::CCType_Time1, CCType::CCType_Time1, var0_fixed, var1_fixed, false);
  expectKept(CCType::CCType_Time1, CCType::CCType_None, var0_fixed, var1_fixed, false);

  expectRemovedBeyondMargin(var0_fixed, var1_fixed);
}

namespace
{
/** @brief The config that test/data/trajopt_collision_config_v0.* hold, written before smooth_max_temperature existed
 */
trajopt_common::TrajOptCollisionConfig makeArchivedConfigV0()
{
  trajopt_common::TrajOptCollisionConfig c(0.025, 2.0);
  c.collision_check_config.type = tesseract::collision::CollisionEvaluatorType::LVS_CONTINUOUS;
  c.collision_check_config.longest_valid_segment_length = 0.04;
  c.collision_coeff_data.setCollisionCoeff("link_a", "link_b", 0.0);
  c.collision_margin_buffer = 0.03;
  c.max_num_cnt = 4;
  return c;
}
}  // namespace

TEST(TrajOptCollisionConfigUnit, LoadsTextArchivesWithoutSmoothMaxTemperature)  // NOLINT
{
  using tesseract::common::Serialization;
  const std::string dir = std::string(TRAJOPT_COMMON_TEST_DATA_DIR) + "/";
  const trajopt_common::TrajOptCollisionConfig expected = makeArchivedConfigV0();

  const auto from_xml = Serialization::fromArchiveFileXML<trajopt_common::TrajOptCollisionConfig>(dir + "trajopt_"
                                                                                                        "collision_"
                                                                                                        "config_v0.xml",
                                                                                                  "TrajOptCollisionConf"
                                                                                                  "ig");
  EXPECT_FALSE(from_xml.smooth_max_temperature.has_value());
  EXPECT_TRUE(from_xml == expected);

  const auto from_json = Serialization::fromArchiveFileJSON<trajopt_common::TrajOptCollisionConfig>(dir + "trajopt_"
                                                                                                          "collision_"
                                                                                                          "config_v0."
                                                                                                          "json",
                                                                                                    "TrajOptCollisionCo"
                                                                                                    "nfig");
  EXPECT_FALSE(from_json.smooth_max_temperature.has_value());
  EXPECT_TRUE(from_json == expected);
}

TEST(TrajOptCollisionConfigUnit, SerializesSmoothMaxTemperature)  // NOLINT
{
  trajopt_common::TrajOptCollisionConfig config = makeArchivedConfigV0();
  tesseract::common::testSerialization<trajopt_common::TrajOptCollisionConfig>(config, "TrajOptCollisionConfigUnset");

  config.smooth_max_temperature = 0.002;
  tesseract::common::testSerialization<trajopt_common::TrajOptCollisionConfig>(config, "TrajOptCollisionConfigSet");

  // Set and unset temperatures do not compare equal, so the round trips above checked the field
  EXPECT_FALSE(config == makeArchivedConfigV0());
}

TEST(TrajOptCollisionConfigUnit, SmoothMaxTemperatureResolution)  // NOLINT
{
  trajopt_common::TrajOptCollisionConfig config = makeArchivedConfigV0();
  EXPECT_EQ(config.getSmoothMaxTemperature(), config.collision_check_config.longest_valid_segment_length);

  config.smooth_max_temperature = 0.002;
  EXPECT_EQ(config.getSmoothMaxTemperature(), 0.002);

  config.smooth_max_temperature = 0.0;
  EXPECT_THROW(config.getSmoothMaxTemperature(), std::runtime_error);  // NOLINT

  config.smooth_max_temperature.reset();
  config.collision_check_config.longest_valid_segment_length = -1.0;
  EXPECT_THROW(config.getSmoothMaxTemperature(), std::runtime_error);  // NOLINT
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
