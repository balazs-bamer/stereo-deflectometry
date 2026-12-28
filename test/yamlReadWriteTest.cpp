// Reads every .yaml file of the test directory into a Deflectometry, writes it to a tmp file, reads that and writes
// it again to a tmp2 file, as the application's load and save do. The tmp file must hold the same data as the
// original, compared as YAML nodes, so comments, map order and formatting don't count. The two written files must be
// identical. Both are written to the yamlReadWriteOutput directory of the test build directory, and kept if a check
// fails. A file whose name starts with "fail" holds a mistake on purpose, so reading it must be rejected with a
// YAML::RepresentationException, and nothing is written then. Separate tests check that Deflectometry rejects a
// missing or wrong wavelength, a wrong thread count, a wrong count of pupil samples, a missing or wrong real camera
// plugin or settings, a missing or wrong real display monitor, a calibration node without its date, and a missing or
// wrong display whiteLuminance, camera quantumEfficiency, responsivity or lensTransmission, and that it writes the
// camera settings and the display monitor back as read. Others check the simulated camera's light, with the
// responsivity derived and given, and that a signal clipping at display white or fringes too faint for the camera's
// range are rejected.

#include "Deflectometry.h"
#include "util/mathUtil.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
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

// A test file holding a mistake on purpose, which Deflectometry must reject.
bool mustFail(fs::path const& aPath) {
  return aPath.stem().string().starts_with("fail");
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

  if(mustFail(original)) {
    EXPECT_THROW(readWrite(original, tmp), YAML::RepresentationException) << "reading " << original;
    return;
  }
  else {} // nothing to do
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

// The top-level threads is optional, 0 if missing, which is one per core, and at most Deflectometry::csThreadCountMax.
// It is written back as read, 0 included, so the file suits any computer.
TEST(DeflectometryThreads, IsOptionalAndWrittenBackAsRead) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealRealPhase3ThbSpline.yaml").string());
  uint32_t const cores = std::max(1u, std::thread::hardware_concurrency());
  auto const written = [](deflectometry::Deflectometry const& aExperiment) {
    YAML::Emitter emitter;
    aExperiment.exportTo(emitter);
    EXPECT_TRUE(emitter.good()) << emitter.GetLastError();
    return YAML::Load(emitter.c_str())["threads"];
  };
  for(uint32_t const given : {0u, 1u, 3u}) {
    YAML::Node node = YAML::Clone(original);
    node["threads"] = given;
    deflectometry::Deflectometry const experiment(node);
    EXPECT_EQ(experiment.getThreadPool().getThreadCount(), given == 0u ? cores : given) << given;
    YAML::Node const threads = written(experiment);
    ASSERT_TRUE(threads && threads.IsScalar()) << given;
    EXPECT_EQ(threads.as<uint32_t>(), given);
  }
  YAML::Node missing = YAML::Clone(original);
  missing.remove("threads");
  deflectometry::Deflectometry const experiment(missing);
  EXPECT_EQ(experiment.getThreadPool().getThreadCount(), cores);
  EXPECT_EQ(written(experiment).as<uint32_t>(1u), 0u);
  for(std::string const wrong : {"-1", "1.5", "x", "1025", "4294967296", "[1]", "{a: 1}"}) {
    YAML::Node node = YAML::Clone(original);
    node["threads"] = YAML::Load(wrong);
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << wrong;
  }
}

// The simulated camera's pupilSamples is optional, 32 if missing (CameraSimulated::csPupilSamplesDefault), positive and
// at most 256 (csPupilSamplesMax). It is written back, also when it was missing, so a later default doesn't change an
// old experiment.
TEST(DeflectometryPupilSamples, IsOptionalAndWrittenBack) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  auto const written = [](YAML::Node const& aRoot) {
    deflectometry::Deflectometry const experiment(aRoot);
    YAML::Emitter emitter;
    experiment.exportTo(emitter);
    EXPECT_TRUE(emitter.good()) << emitter.GetLastError();
    return YAML::Load(emitter.c_str())["camera"]["simulated"]["pupilSamples"];
  };
  for(uint32_t const given : {1u, 32u, 7u, 256u}) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["simulated"]["pupilSamples"] = given;
    YAML::Node const samples = written(node);
    ASSERT_TRUE(samples && samples.IsScalar()) << given;
    EXPECT_EQ(samples.as<uint32_t>(), given);
  }
  YAML::Node missing = YAML::Clone(original);
  missing["camera"]["simulated"].remove("pupilSamples");
  ASSERT_FALSE(missing["camera"]["simulated"].contains("pupilSamples"));  // operator[] would add an undefined entry
  EXPECT_EQ(written(missing).as<uint32_t>(0u), 32u);
  for(std::string const wrong : {"0", "-1", "1.5", "x", "257", "4294967296", ".inf", "[1]", "{a: 1}"}) {
    YAML::Node node = YAML::Clone(original);
    node["camera"]["simulated"]["pupilSamples"] = YAML::Load(wrong);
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

// The real display's monitor is required, a map with the model, a text, not empty. The connector is optional, a text
// too, and written back only if given. The file reads without the calibration code too.
TEST(DeflectometryDisplayMonitor, IsRequiredAndWrittenBack) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealRealPhase3ThbSpline.yaml").string());
  ASSERT_NO_THROW(deflectometry::Deflectometry{original});
  YAML::Node missing = YAML::Clone(original);
  missing["display"].remove("monitor");
  EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException);
  for(std::string const wrong : {"x", "[a, b]", "{connector: DP-5}", "{model: }", "{model: ''}", "{model: [a]}",
                                 "{model: a, connector: }", "{model: a, connector: ''}",
                                 "{model: a, connector: {b: c}}"}) {
    YAML::Node node = YAML::Clone(original);
    node["display"]["monitor"] = YAML::Load(wrong);
    EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << wrong;
  }
  for(std::string const given : {"{model: Philips FTV, connector: DP-5}", "{model: 'null'}"}) {
    YAML::Node node = YAML::Clone(original);
    node["display"]["monitor"] = YAML::Load(given);
    deflectometry::Deflectometry const experiment(node);
    YAML::Emitter emitter;
    experiment.exportTo(emitter);
    ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
    YAML::Node const written = YAML::Load(emitter.c_str())["display"]["monitor"];
    ASSERT_TRUE(written.IsMap()) << given;
    EXPECT_EQ(written.size(), node["display"]["monitor"].size()) << given;
    for(auto const& entry : node["display"]["monitor"]) {
      std::string const name = entry.first.Scalar();
      ASSERT_TRUE(written[name] && written[name].IsScalar()) << given << ' ' << name;
      EXPECT_EQ(written[name].Scalar(), entry.second.Scalar()) << given << ' ' << name;
    }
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

// The display's whiteLuminance is required and positive, the camera's quantumEfficiency required and in (0 : 1], for
// the real devices too. The simulated camera's responsivity is optional and positive, its lensTransmission required
// and in (0 : 1].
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
    YAML::Node missingQe = YAML::Clone(original);
    missingQe["camera"].remove("quantumEfficiency");
    EXPECT_THROW(deflectometry::Deflectometry{missingQe}, YAML::RepresentationException) << file;
    for(std::string const wrong : {"0", "-0.5", "1.01", ".nan", ".inf"}) {
      YAML::Node node = YAML::Clone(original);
      node["camera"]["quantumEfficiency"] = wrong;
      EXPECT_THROW(deflectometry::Deflectometry{node}, YAML::RepresentationException) << file << ": " << wrong;
    }
    YAML::Node perfect = YAML::Clone(original);
    perfect["camera"]["quantumEfficiency"] = "1";
    EXPECT_NO_THROW(deflectometry::Deflectometry{perfect}) << file;
  }
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  YAML::Node missing = YAML::Clone(original);
  missing["camera"]["simulated"].remove("lensTransmission");
  EXPECT_THROW(deflectometry::Deflectometry{missing}, YAML::RepresentationException);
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

// The luminances of the simulated display in aRoot relative to display white, at normal incidence.
struct Luminances {
  double black;
  double white;
  double ambient;  // the larger of the two ambient lights
};

Luminances simulatedLuminances(YAML::Node const& aRoot) {
  YAML::Node const display = aRoot["display"]["simulated"];
  PolynomApprox const transferFunction(display["transferFunction"]);
  double const blackLevel = display["blackLevel"].as<double>();
  return {transferFunction.eval(0.) + blackLevel, transferFunction.eval(1.) + blackLevel,
          std::max(aRoot["ambientLight"][0].as<double>(), aRoot["ambientLight"][1].as<double>())};
}

// The responsivity CameraSimulated derives when aRoot has none: pixel area × quantumEfficiency × 9·10¹⁵ photons per
// lumen, CameraSimulated::csPhotonsPerLumen.
double derivedResponsivity(YAML::Node const& aRoot) {
  double const pixelSide = aRoot["camera"]["pixelSize"].as<double>() * 1e-3;  // m
  return pixelSide * pixelSide * aRoot["camera"]["quantumEfficiency"].as<double>() * 9e15;
}

// The electrons per second that the simulated camera in aRoot collects on the optical axis from display white with
// aResponsivity: π/4 · whiteLuminance · lensTransmission / fStop² · aResponsivity.
double whiteElectronRate(YAML::Node const& aRoot, double const aResponsivity) {
  double const fStop = aRoot["camera"]["fStop"].as<double>();
  return std::numbers::pi / 4. * aRoot["display"]["whiteLuminance"].as<double>()
       * aRoot["camera"]["simulated"]["lensTransmission"].as<double>() / (fStop * fStop) * aResponsivity;
}

// A copy of aRoot with the exposure that gives aSignal of full scale at 0 dB gain for aLuminance relative to display
// white, with aRate electrons per second from display white.
YAML::Node exposed(YAML::Node const& aRoot, double const aRate, double const aSignal, double const aLuminance) {
  YAML::Node result = YAML::Clone(aRoot);
  result["camera"]["exposure"] = aSignal * aRoot["camera"]["fullWell"].as<double>() / (aLuminance * aRate);
  return result;
}

// The test files have no responsivity, so the simulated camera derives it, about 294 000 electrons per second on the
// optical axis from display white at f/8, see whiteElectronRate(). Display white with the larger ambient light must
// stay below 0.95 of full scale, and the fringes from display black to white must span at least 0.3. The exposures
// 0.1 % inside and outside either limit also check the derived rate to 0.1 %.
TEST(DeflectometrySignal, FitsTheCameraRange) {
  YAML::Node const original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  ASSERT_NO_THROW(deflectometry::Deflectometry{original});
  ASSERT_EQ(original["camera"]["gain"].as<double>(), 0.);
  ASSERT_FALSE(original["camera"]["simulated"]["responsivity"]);
  Luminances const luminance = simulatedLuminances(original);
  double const     peak      = luminance.white + luminance.ambient;
  double const     swing     = luminance.white - luminance.black;
  double const     rate      = whiteElectronRate(original, derivedResponsivity(original));
  EXPECT_NO_THROW(deflectometry::Deflectometry{exposed(original, rate, .95 * .999, peak)});
  EXPECT_THROW(deflectometry::Deflectometry{exposed(original, rate, .95 * 1.001, peak)}, YAML::RepresentationException);
  EXPECT_NO_THROW(deflectometry::Deflectometry{exposed(original, rate, .3 * 1.001, swing)});
  EXPECT_THROW(deflectometry::Deflectometry{exposed(original, rate, .3 * .999, swing)}, YAML::RepresentationException);
  // From f/8 to f/4 the light is 4 times as much, so the file's exposure clips, and a quarter of it is fine again.
  YAML::Node opened = YAML::Clone(original);
  opened["camera"]["fStop"] = 4;
  EXPECT_THROW(deflectometry::Deflectometry{opened}, YAML::RepresentationException);
  opened["camera"]["exposure"] = original["camera"]["exposure"].as<double>() / 4.;
  EXPECT_NO_THROW(deflectometry::Deflectometry{opened});
}

// A given responsivity replaces the derived one, here the test files' former value, a tenth of the derived. The
// exposures 0.1 % inside and outside the clipping limit check that it is used, and it is written back. The test files
// have none, so YamlReadWrite.RoundTrip checks that a derived one isn't written back.
TEST(DeflectometryLight, GivenResponsivityIsUsedAndWrittenBack) {
  YAML::Node original =
      YAML::LoadFile((fs::path(DEFLECTOMETRY_TEST_SOURCE_DIR) / "idealSimulationPhase3ThbSpline.yaml").string());
  ASSERT_EQ(original["camera"]["gain"].as<double>(), 0.);
  ASSERT_FALSE(original["camera"]["simulated"]["responsivity"]);
  double constexpr responsivity = 6735.437191649012;
  original["camera"]["simulated"]["responsivity"] = "6735.437191649012";
  Luminances const luminance = simulatedLuminances(original);
  double const     peak      = luminance.white + luminance.ambient;
  double const     rate      = whiteElectronRate(original, responsivity);
  EXPECT_NO_THROW(deflectometry::Deflectometry{exposed(original, rate, .95 * .999, peak)});
  EXPECT_THROW(deflectometry::Deflectometry{exposed(original, rate, .95 * 1.001, peak)}, YAML::RepresentationException);
  deflectometry::Deflectometry const experiment(exposed(original, rate, .8, peak));
  YAML::Emitter emitter;
  experiment.exportTo(emitter);
  ASSERT_TRUE(emitter.good()) << emitter.GetLastError();
  YAML::Node const written = YAML::Load(emitter.c_str())["camera"]["simulated"]["responsivity"];
  ASSERT_TRUE(written);
  EXPECT_EQ(written.as<double>(), responsivity);
}

} // namespace
