// Reads every .yaml file of the test directory into a Deflectometry, writes it to a tmp file, reads that and writes
// it again to a tmp2 file, as the application's load and save do. The tmp file must hold the same data as the
// original, compared as YAML nodes, so comments, map order and formatting don't count. The two written files must be
// identical. Both are written to the yamlReadWriteOutput directory of the test build directory, and kept if a check
// fails. Separate tests check that Deflectometry rejects a missing or wrong wavelength, a missing or wrong real camera
// plugin or settings, a calibration node without its date, and a missing or wrong display whiteLuminance, camera
// responsivity or lensTransmission, and that it writes the camera settings back as read. Another checks the simulated
// camera's light and that a signal clipping at display white or fringes too faint for the camera's range are rejected.

#include "Deflectometry.h"
#include "mathUtil.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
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

char const* typeName(YAML::Node const& aNode) {
  switch(aNode.Type()) {
  case YAML::NodeType::Null:     return "null";
  case YAML::NodeType::Scalar:   return "scalar";
  case YAML::NodeType::Sequence: return "sequence";
  case YAML::NodeType::Map:      return "map";
  default:                       return "undefined";
  }
}

// Scalars are equal if their text is, or if both are numbers or both are booleans of the same value, because the
// writer may spell a value differently, 5e-2 as 0.05 for example.
bool sameScalar(YAML::Node const& aOriginal, YAML::Node const& aWritten) {
  double originalNumber = 0.;
  double writtenNumber  = 0.;
  bool   originalBool   = false;
  bool   writtenBool    = false;
  if(aOriginal.Scalar() == aWritten.Scalar()) {
    return true;
  }
  else if(YAML::convert<double>::decode(aOriginal, originalNumber) &&
          YAML::convert<double>::decode(aWritten, writtenNumber)) {
    return originalNumber == writtenNumber || (std::isnan(originalNumber) && std::isnan(writtenNumber));
  }
  else if(YAML::convert<bool>::decode(aOriginal, originalBool) && YAML::convert<bool>::decode(aWritten, writtenBool)) {
    return originalBool == writtenBool;
  }
  else {
    return false;
  }
}

// Appends a line to aDifferences for each place where aWritten doesn't hold the same data as aOriginal. aPath is where
// the two nodes are, like /camera/simulated/lens[2], empty for the root.
void compareNodes(YAML::Node const& aOriginal, YAML::Node const& aWritten, std::string const& aPath,
                  std::vector<std::string>& aDifferences) {
  std::string const where = aPath.empty() ? std::string("/") : aPath;
  if(aOriginal.Type() != aWritten.Type()) {
    aDifferences.push_back(where + ": " + typeName(aOriginal) + " became " + typeName(aWritten));
  }
  else if(aOriginal.IsScalar()) {
    if(!sameScalar(aOriginal, aWritten)) {
      aDifferences.push_back(where + ": " + aOriginal.Scalar() + " became " + aWritten.Scalar());
    }
    else {} // nothing to do
  }
  else if(aOriginal.IsSequence()) {
    if(aOriginal.size() != aWritten.size()) {
      aDifferences.push_back(where + ": " + std::to_string(aOriginal.size()) + " elements became " +
                             std::to_string(aWritten.size()));
    }
    else {
      for(std::size_t i = 0; i < aOriginal.size(); ++i) {
        compareNodes(aOriginal[i], aWritten[i], aPath + '[' + std::to_string(i) + ']', aDifferences);
      }
    }
  }
  else if(aOriginal.IsMap()) {
    for(auto const& entry : aOriginal) {
      std::string const key = entry.first.Scalar();
      if(!entry.first.IsScalar()) {
        aDifferences.push_back(where + ": a " + typeName(entry.first) + " key, not compared");
      }
      else if(!aWritten.contains(key)) {
        aDifferences.push_back(aPath + '/' + key + ": not written");
      }
      else {
        compareNodes(entry.second, aWritten[key], aPath + '/' + key, aDifferences);
      }
    }
    for(auto const& entry : aWritten) {
      if(entry.first.IsScalar() && !aOriginal.contains(entry.first.Scalar())) {
        aDifferences.push_back(aPath + '/' + entry.first.Scalar() + ": written, but not in the original");
      }
      else {} // nothing to do
    }
  }
  else {} // nothing to do, both null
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

TEST_P(YamlReadWrite, RoundTrip) {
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
  std::vector<std::string> differences;
  compareNodes(YAML::LoadFile(original.string()), YAML::LoadFile(tmp.string()), std::string(), differences);
  std::string listed;
  for(auto const& difference : differences) {
    listed += "\n  " + difference;
  }
  EXPECT_TRUE(differences.empty()) << "data of " << original << " differs in " << tmp << ":" << listed;
  std::string const first  = readText(tmp);
  std::string const second = readText(tmp2);
  EXPECT_FALSE(first.empty());
  EXPECT_EQ(first, second) << "compare " << tmp << " and " << tmp2;
  if(differences.empty() && !first.empty() && first == second) {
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

// The top-level wavelength is required and visible, between Deflectometry::csColorLimitBlue and csColorLimitRed. The file reads without the calibration code too.
TEST(DeflectometryWavelength, IsRequiredAndVisible) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  ASSERT_NO_THROW(deflectometry::Deflectometry{original});
  YAML::Node missing = YAML::Clone(original);
  missing.remove("wavelength");
  EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException);
  for(std::string const wrong : {"0", "-0.00055", ".nan", ".inf", "0.0003", "0.0008"}) {
    YAML::Node node = YAML::Clone(original);
    node["wavelength"] = wrong;
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << wrong;
  }
}

// The real camera's plugin is required and not empty, its settings a map of strings to strings, required even if
// empty. No test file has settings, so this one checks that they are written back as read, values YAML could misread
// too. The file reads without the calibration code too.
TEST(DeflectometryCameraPlugin, IsRequiredAndSettingsWrittenBack) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealRealPhase3ThbSpline.yaml").string());
  ASSERT_NO_THROW(deflectometry::Deflectometry{original});
  for(std::string const key : {"plugin", "settings"}) {
    YAML::Node missing = YAML::Clone(original);
    missing["camera"].remove(key);
    EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException) << key;
  }
  YAML::Node empty = YAML::Clone(original);
  empty["camera"]["plugin"] = "";
  EXPECT_THROW(deflectometry::Deflectometry{empty}, YAML::RepresentationException);
  for(std::string const wrong : {"x", "[a, b]", "{a: }", "{a: [1, 2]}", "{a: {b: c}}", "{[a]: b}"}) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["settings"] = YAML::Load(wrong);
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << wrong;
  }
  YAML::Node node = YAML::Clone(original);
  node["camera"]["settings"] = YAML::Load(R"({integration_time: 0.05, flip: "null", blank: "", "a: b": "x, y"})");
  deflectometry::Deflectometry const experiment(node);
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  YAML::Node const written = YAML::Load(emitter.c_str())["camera"]["settings"];
  ASSERT_TRUE(written.IsMap());
  EXPECT_EQ(written.size(), node["camera"]["settings"].size());
  for(auto const& entry : node["camera"]["settings"]) {
    std::string const name = entry.first.Scalar();
    ASSERT_TRUE(written[name] && written[name].IsScalar()) << name;
    EXPECT_EQ(written[name].Scalar(), entry.second.Scalar()) << name;
  }
}

// The camera's and the display's calibration node both need the date.
TEST(DeflectometryCalibrationDate, IsRequired) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  for(std::string const device : {"camera", "display"}) {
    YAML::Node node = YAML::Clone(original);
    ASSERT_TRUE(node[device]["calibration"]["date"]) << device;
    node[device]["calibration"].remove("date");
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << device;
  }
}

// The display's whiteLuminance is required and positive, for the real display too. The simulated camera's responsivity
// is required and positive, its lensTransmission required and in (0 : 1].
TEST(DeflectometryLight, IsRequiredAndValid) {
  for(std::string const file : {"idealSimulationPhase3ThbSpline.yaml", "idealRealPhase3ThbSpline.yaml"}) {
    YAML::Node const original = YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / file).string());
    ASSERT_NO_THROW(deflectometry::Deflectometry{original}) << file;
    YAML::Node missing = YAML::Clone(original);
    missing["display"].remove("whiteLuminance");
    EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException) << file;
    for(std::string const wrong : {"0", "-400", ".nan", ".inf"}) {
      YAML::Node node = YAML::Clone(original);
      node["display"]["whiteLuminance"] = wrong;
      EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << file << ": " << wrong;
    }
  }
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  for(std::string const key : {"responsivity", "lensTransmission"}) {
    YAML::Node missing = YAML::Clone(original);
    missing["camera"]["simulated"].remove(key);
    EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException) << key;
  }
  for(std::string const wrong : {"0", "-1", ".nan", ".inf"}) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["simulated"]["responsivity"] = wrong;
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << "responsivity " << wrong;
  }
  for(std::string const wrong : {"0", "-0.5", "1.01", ".nan", ".inf"}) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["simulated"]["lensTransmission"] = wrong;
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << "lensTransmission " << wrong;
  }
  YAML::Node lossless = YAML::Clone(original);
  lossless["camera"]["simulated"]["lensTransmission"] = "1";
  EXPECT_NO_THROW(deflectometry::Deflectometry{lossless});
}

// The simulated camera collects π/4 · whiteLuminance · lensTransmission / fStop² · responsivity electrons per second on
// the optical axis from display white, 29756.25 in the test files at f/8, the former whiteElectronRate. Display white
// with the larger ambient light must stay below 0.95 of full scale, and the fringes from display black to white must
// span at least 0.3. The exposures 0.1 % inside and outside either limit also check the rate to 0.1 %.
TEST(DeflectometrySignal, FitsTheCameraRange) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  ASSERT_NO_THROW(deflectometry::Deflectometry{original});
  ASSERT_EQ(original["camera"]["gain"].as<double>(), 0.);
  YAML::Node const display = original["display"]["simulated"];
  PolynomApprox const transferFunction(display["transferFunction"]);
  double const blackLevel = display["blackLevel"].as<double>();
  double const black      = transferFunction.eval(0.) + blackLevel;
  double const white      = transferFunction.eval(1.) + blackLevel;
  double const ambient    = std::max(original["ambientLight"][0].as<double>(), original["ambientLight"][1].as<double>());
  double const fullWell   = original["camera"]["fullWell"].as<double>();
  double constexpr rate   = 29756.25;
  // The configuration with the exposure that gives aSignal of full scale for aLuminance relative to display white.
  auto const exposed = [&](double const aSignal, double const aLuminance) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["exposure"] = aSignal * fullWell / (aLuminance * rate);
    return node;
  };
  EXPECT_NO_THROW(deflectometry::Deflectometry{exposed(.95 * .999, white + ambient)});
  EXPECT_THROW(deflectometry::Deflectometry{exposed(.95 * 1.001, white + ambient)}, YAML::RepresentationException);
  EXPECT_NO_THROW(deflectometry::Deflectometry{exposed(.3 * 1.001, white - black)});
  EXPECT_THROW(deflectometry::Deflectometry{exposed(.3 * .999, white - black)}, YAML::RepresentationException);
  // From f/8 to f/4 the light is 4 times as much, so the file's exposure clips, and a quarter of it is fine again.
  YAML::Node opened = YAML::Clone(original);
  opened["camera"]["fStop"] = 4;
  EXPECT_THROW(deflectometry::Deflectometry{opened}, YAML::RepresentationException);
  opened["camera"]["exposure"] = original["camera"]["exposure"].as<double>() / 4.;
  EXPECT_NO_THROW(deflectometry::Deflectometry{opened});
}

} // namespace
