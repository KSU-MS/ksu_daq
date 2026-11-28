// The generated decoders against the Python logger: every frame in the vectors file
// (codegen/gen_test_vectors.py) must decode to the same serialized message.
#include "ksu_can_decode.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::string vectors_path;

std::vector<uint8_t> unhex(const std::string& text) {
  std::vector<uint8_t> out;
  if (text == "-") {
    return out;
  }
  for (size_t i = 0; i + 1 < text.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoul(text.substr(i, 2), nullptr, 16)));
  }
  return out;
}

std::string hex(const std::string& bytes) {
  static const char digits[] = "0123456789abcdef";
  std::string out;
  for (unsigned char c : bytes) {
    out += digits[c >> 4];
    out += digits[c & 15];
  }
  return out;
}

TEST(Decode, MatchesThePythonLogger) {
  std::ifstream in(vectors_path);
  ASSERT_TRUE(in) << "can't read " << vectors_path;

  ksu_can::Decoder decoder;
  size_t frames = 0, python_drops = 0, mismatches = 0;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream fields(line);
    std::string key_text, data_text, expected;
    fields >> key_text >> data_text >> expected;
    const uint32_t key = static_cast<uint32_t>(std::stoul(key_text, nullptr, 16));
    const auto data = unhex(data_text);
    ++frames;

    auto* message = decoder.decode(key & 0x1FFFFFFFu, (key & 0x80000000u) != 0, data.data(), data.size());
    if (expected == "DROP") {
      // The Python logger refuses it (too short, or an unknown multiplexer value): so must we
      ++python_drops;
      if (message != nullptr) {
        ADD_FAILURE() << message->GetDescriptor()->name() << " 0x" << key_text << " " << data_text
                      << ": dropped by the Python logger, decoded here as " << message->ShortDebugString();
        ++mismatches;
      }
      continue;
    }
    if (message == nullptr) {
      ADD_FAILURE() << "0x" << key_text << " " << data_text << ": not decoded";
      ++mismatches;
      continue;
    }
    std::string actual;
    ASSERT_TRUE(message->SerializeToString(&actual));
    const std::string want = expected == "-" ? "" : expected;
    if (hex(actual) != want) {
      std::unique_ptr<google::protobuf::Message> python(message->New());
      const auto bytes = unhex(want);
      (void)python->ParseFromString(std::string(bytes.begin(), bytes.end()));
      ADD_FAILURE() << message->GetDescriptor()->name() << " 0x" << key_text << " " << data_text << "\n  C++:    "
                    << message->ShortDebugString() << "\n  Python: " << python->ShortDebugString();
      if (++mismatches >= 20) {
        break;
      }
    }
  }
  EXPECT_GT(frames, 0u);
  std::cout << frames << " frames, " << python_drops << " dropped by the Python logger, " << mismatches
            << " mismatches\n";
}

TEST(Decode, UnknownIds) {
  ksu_can::Decoder decoder;
  const uint8_t data[8] = {};
  // A standard ID no message uses
  uint32_t unused = 0;
  for (uint32_t id = 0x7FF; id > 0; --id) {
    bool used = false;
    for (const auto& info : ksu_can::messages()) {
      used = used || (!info.extended && info.id == id);
    }
    if (!used) {
      unused = id;
      break;
    }
  }
  EXPECT_EQ(decoder.decode(unused, false, data, sizeof(data)), nullptr);
  // Short frames are among the vectors
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  if (argc != 2) {
    std::cerr << "usage: " << argv[0] << " <decode_vectors.txt>\n";
    return 2;
  }
  vectors_path = argv[1];
  return RUN_ALL_TESTS();
}
