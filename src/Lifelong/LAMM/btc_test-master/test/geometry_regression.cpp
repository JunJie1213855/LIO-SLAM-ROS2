#include "multi_mapping.h"
#include <iostream>
#include <stdexcept>
#include <set>
#include <tuple>

namespace {
void check(bool pass, const char* message) {
  if (!pass) throw std::runtime_error(message);
}
BinaryDescriptor point(double x, double y, unsigned char score) {
  BinaryDescriptor result;
  result.location_ = Eigen::Vector3d(x, y, 0);
  result.summary_ = score;
  result.occupy_array_.assign(score, true);
  return result;
}
Eigen::Affine3d pose(double x, double y, double z, double yaw, double pitch) {
  Eigen::Affine3d p = Eigen::Affine3d::Identity();
  p.translate(Eigen::Vector3d(x, y, z));
  p.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  p.rotate(Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
  return p;
}
void nmsRegression() {
  ConfigSetting config;
  config.non_max_suppression_radius_ = 1;
  std::vector<BinaryDescriptor> tied{point(0, 0, 5), point(.5, 0, 5)};
  non_max_suppression(config, tied);
  check(tied.size() == 1, "NMS deleted both equal-score neighboring corners");
  std::vector<BinaryDescriptor> plateau{
      point(0, 0, 5), point(.75, 0, 5), point(1.5, 0, 5)};
  non_max_suppression(config, plateau);
  check(plateau.size() == 2, "discarded corners must not suppress distant plateau peaks");
  std::vector<BinaryDescriptor> strong{point(0, 0, 5), point(.5, 0, 6)};
  non_max_suppression(config, strong);
  check(strong.size() == 1 && strong.front().summary_ == 6,
        "NMS must retain the stronger neighboring corner");
  std::vector<BinaryDescriptor> separated{
      point(0, 0, 5), point(3, 0, 5), point(0, 3, 5)};
  non_max_suppression(config, separated);
  check(separated.size() == 3, "NMS removed separated corners");
  config.descriptor_near_num_ = 3;
  config.descriptor_min_len_ = 1;
  config.descriptor_max_len_ = 10;
  config.std_side_resolution_ = .2;
  std::vector<STD> triangles;
  generate_std(config, separated, 0, triangles);
  check(!triangles.empty(), "retained corners must support triangle descriptors");
}
void frameRegression() {
  const auto target_map_from_source_map = pose(12, -8, 2, .8, -.3);
  const auto source_anchor = pose(3, 4, -1, -.5, .2);
  const auto target_anchor = pose(-2, 6, 1, .4, -.2);
  const Eigen::Affine3d local_measurement = target_anchor.inverse() *
      target_map_from_source_map * source_anchor;
  const auto map = lamm::targetMapFromSourceMap(
      source_anchor, target_anchor, local_measurement);
  check(map.matrix().isApprox(target_map_from_source_map.matrix(), 1e-10),
        "local registration must recover the map-to-map transform");
  const auto source_scan = source_anchor * pose(2, 1, .2, .3, .1);
  const auto target_scan = target_anchor * pose(-1, 3, -.4, -.2, .15);
  const auto scan_measurement = lamm::scanLoopMeasurement(
      source_anchor, target_anchor, source_scan, target_scan, local_measurement);
  check((target_scan * scan_measurement).matrix().isApprox(
            (target_map_from_source_map * source_scan).matrix(), 1e-10),
        "per-scan loop measurement must align scans in the target map");
  const auto another_source_anchor = pose(8, -5, 1, .9, .1);
  const auto another_target_anchor = pose(1, 2, 3, -.6, -.2);
  const Eigen::Affine3d another_measurement = another_target_anchor.inverse() *
      target_map_from_source_map * another_source_anchor;
  const auto other_map = lamm::targetMapFromSourceMap(
      another_source_anchor, another_target_anchor, another_measurement);
  check(map.inverse().translation().isApprox(other_map.inverse().translation(), 1e-10),
        "consistency filtering must be independent of which anchor pair matched");
}
void candidateRegression() {
  ConfigSetting config;
  config.descriptor_near_num_ = 8;
  config.descriptor_min_len_ = .1;
  config.descriptor_max_len_ = 30;
  config.std_side_resolution_ = .2;
  config.rough_dis_threshold_ = 1e-7;
  config.similarity_threshold_ = .65;
  config.skip_near_num_ = 1;
  config.candidate_num_ = 5;
  const std::vector<BinaryDescriptor> corners{
      point(0, 0, 5), point(3, 0, 5), point(0, 3, 5), point(4, 5, 5),
      point(9, 2, 5), point(7, 8, 5), point(2, 9, 5), point(10, 10, 5)};
  std::vector<STD> history;
  generate_std(config, corners, 0, history);
  check(history.size() >= 4, "candidate fixture requires enough triangles");
  std::unordered_map<STD_LOC, std::vector<STD>> database;
  add_STD(database, history);
  auto query = history;
  using Key = std::tuple<double, double, double>;
  const auto key = [](const STD& d) {
    return Key(d.triangle_.x(), d.triangle_.y(), d.triangle_.z());
  };
  std::set<Key> expected;
  for (auto& d : query) { d.frame_number_ = 10; expected.insert(key(d)); }
  for (int repeat = 0; repeat < 4; ++repeat) {
    std::vector<STDMatchList> candidates;
    candidate_searcher_old(config, database, query, candidates);
    std::set<Key> found;
    for (const auto& c : candidates)
      for (const auto& match : c.match_list_) found.insert(key(match.first));
    check(found == expected, "parallel retrieval lost an exactly matching triangle");
  }
}
void smallClusterRegression() {
  Eigen::Vector3d center;
  double fraction = .5, convergence = 1, radius = 0, sigma = 0;
  int iterations = 100;
  meanRansac({}, center, fraction, iterations, convergence, radius, sigma);
  check(center.allFinite() && center.norm() == 0,
        "empty loop sets must not generate a NaN centroid");
  meanRansac({Eigen::Vector3d(12.123456789, -4, 1)}, center,
             fraction, iterations, convergence, radius, sigma);
  check(center.allFinite() && radius == 0 && sigma == 0,
        "a single loop must have a finite center and zero statistical radius");
  meanRansac({Eigen::Vector3d(12, -4, 1), Eigen::Vector3d(12.2, -4, 1)},
             center, fraction, iterations, convergence, radius, sigma);
  check(std::abs(radius - .1) < 1e-10 && std::abs(sigma - .1) < 1e-10,
        "small non-identical loop clusters must not get a zero rejection radius");
}
}  // namespace
int main() {
  try {
    nmsRegression();
    frameRegression();
    candidateRegression();
    smallClusterRegression();
    std::cout << "PASS: NMS ties/plateaus, triangle retrieval, map/anchor/scan frames, small loop clusters\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
