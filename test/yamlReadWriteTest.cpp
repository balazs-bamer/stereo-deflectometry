// Reads every .yaml file of the test directory into a Deflectometry, writes it to a tmp file, reads that and writes
// it again to a tmp2 file, as the application's load and save do. The two written files must be identical.
// Both are written to the yamlReadWriteOutput directory of the test build directory, and kept if they differ.

#include "Deflectometry.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>


namespace {

namespace fs = std::filesystem;

std::vector<fs::path> listYamlFiles() {
  std::vector<fs::path> result;
  for(auto const& entry : fs::directory_iterator(DEFLECTOMETRY_TEST_SOURCE_DIR)) {
    if(entry.is_regular_file() && entry.path().extension() == ".yaml") {
      result.push_back(entry.path());
    }
    else {} // nothing to do
  }
  std::sort(result.begin(), result.end());
  return result;
}

// Reads the configuration in aFrom and writes it to aTo. Throws on any error.
void readWrite(fs::path const& aFrom, fs::path const& aTo) {
  deflectometry::Deflectometry const experiment(YAML::LoadFile(aFrom.string()));
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  if(!emitter.good()) {
    throw std::runtime_error("YAML emitter: " + emitter.GetLastError());
  }
  else {} // nothing to do
  std::ofstream file(aTo, std::ios::binary);
  file << emitter.c_str() << '\n';  // the emitter doesn't end the last line, the application adds it too
  if(!file) {
    throw std::runtime_error("can't write " + aTo.string());
  }
  else {} // nothing to do
}

std::string readText(fs::path const& aPath) {
  std::ifstream file(aPath, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

// Without the calibration code, Deflectometry rejects phaseMeasure 7 and dual, and a Zernike reference mirror in
// simulation. Returns why the file can't be read then, or an empty string.
std::string needsCalibration(fs::path const& aPath) {
#ifdef USE_CALIBRATION
  (void)aPath;
  return {};
#else
  YAML::Node const root         = YAML::LoadFile(aPath.string());
  YAML::Node const phaseMeasure = root["phaseMeasure"];
  YAML::Node const mirror       = root["mirror"];
  YAML::Node const reference    = mirror ? mirror["reference"] : YAML::Node();
  std::string const type        = phaseMeasure ? phaseMeasure["type"].as<std::string>("") : std::string();
  if(type == "7" || type == "dual") {
    return "phaseMeasure " + type;
  }
  else if(root["simulation"].as<bool>(false) && reference && reference["zernike"]) {
    return "Zernike reference mirror";
  }
  else {
    return {};
  }
#endif
}

class YamlReadWrite : public ::testing::TestWithParam<fs::path> {};

TEST_P(YamlReadWrite, SecondWriteEqualsFirst) {
  fs::path const original = GetParam();
  std::string const reason = needsCalibration(original);
  if(!reason.empty()) {
    GTEST_SKIP() << reason << " needs the calibration code";
  }
  else {} // nothing to do
  fs::path const directory = fs::path(DEFLECTOMETRY_TEST_BINARY_DIR) / "yamlReadWriteOutput";
  fs::create_directories(directory);
  fs::path const tmp  = directory / (original.stem().string() + ".tmp.yaml");
  fs::path const tmp2 = directory / (original.stem().string() + ".tmp2.yaml");

  ASSERT_NO_THROW(readWrite(original, tmp)) << "reading " << original;
  ASSERT_NO_THROW(readWrite(tmp, tmp2)) << "reading " << tmp;
  std::string const first  = readText(tmp);
  std::string const second = readText(tmp2);
  EXPECT_FALSE(first.empty());
  EXPECT_EQ(first, second) << "compare " << tmp << " and " << tmp2;
  if(!first.empty() && first == second) {
    fs::remove(tmp);
    fs::remove(tmp2);
  }
  else {} // kept for inspection
}

// The file name without extension, as a test name: only letters, digits and underscores.
std::string testName(::testing::TestParamInfo<fs::path> const& aInfo) {
  std::string result = aInfo.param.stem().string();
  std::replace_if(result.begin(), result.end(), [](unsigned char aChar) { return !std::isalnum(aChar); }, '_');
  return result;
}

INSTANTIATE_TEST_SUITE_P(TestDirectory, YamlReadWrite, ::testing::ValuesIn(listYamlFiles()), testName);

} // namespace
