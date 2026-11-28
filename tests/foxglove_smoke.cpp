// Links the vehicle's compiled-in schema with the Foxglove SDK: one channel per message,
// named as the Python logger names them, each logging one empty message to an MCAP file.
#include <foxglove/channel.hpp>
#include <foxglove/mcap.hpp>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/dynamic_message.h>

#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

int main(int argc, const char* argv[]) {
  if (argc != 2) {
    std::cerr << "usage: " << argv[0] << " <out.mcap>\n";
    return 2;
  }

  const auto* file = google::protobuf::DescriptorPool::generated_pool()->FindFileByName("ksu_can.proto");
  if (file == nullptr || file->message_type_count() == 0) {
    std::cerr << "ksu_can.proto is not compiled in\n";
    return 1;
  }

  foxglove::McapWriterOptions options = {};
  options.path = argv[1];
  auto writer = foxglove::McapWriter::create(options);
  if (!writer.has_value()) {
    std::cerr << "MCAP writer: " << foxglove::strerror(writer.error()) << '\n';
    return 1;
  }

  google::protobuf::FileDescriptorSet set;
  file->CopyTo(set.add_file());
  const std::string schema_data = set.SerializeAsString();

  std::vector<foxglove::RawChannel> channels;
  for (int i = 0; i < file->message_type_count(); ++i) {
    const auto* message = file->message_type(i);
    foxglove::Schema schema;
    schema.name = std::string(message->full_name());
    schema.encoding = "protobuf";
    schema.data = reinterpret_cast<const std::byte*>(schema_data.data());
    schema.data_len = schema_data.size();

    auto channel = foxglove::RawChannel::create(std::string(message->name()) + "_data", "protobuf", std::move(schema));
    if (!channel.has_value()) {
      std::cerr << message->name() << ": " << foxglove::strerror(channel.error()) << '\n';
      return 1;
    }
    const std::string data =
      google::protobuf::MessageFactory::generated_factory()->GetPrototype(message)->SerializeAsString();
    channel->log(reinterpret_cast<const std::byte*>(data.data()), data.size());
    channels.push_back(std::move(channel.value()));
  }

  if (auto err = writer->close(); err != foxglove::FoxgloveError::Ok) {
    std::cerr << "closing MCAP: " << foxglove::strerror(err) << '\n';
    return 1;
  }
  std::cout << channels.size() << " channels in " << argv[1] << " ("
            << std::filesystem::file_size(argv[1]) << " bytes)\n";
  return 0;
}
