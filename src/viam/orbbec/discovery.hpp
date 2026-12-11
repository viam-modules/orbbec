#pragma once
#include <memory>

#include <viam/sdk/config/resource.hpp>
#include <viam/sdk/services/discovery.hpp>

#include <libobsensor/ObSensor.hpp>

namespace discovery {

class OrbbecDiscovery : public viam::sdk::Discovery {
   public:
    explicit OrbbecDiscovery(const viam::sdk::Dependencies& dependencies,
                             const viam::sdk::ResourceConfig& configuration,
                             std::shared_ptr<ob::Context> ctx);
    std::vector<viam::sdk::ResourceConfig> discover_resources(const viam::sdk::ProtoStruct& extra) override;
    viam::sdk::ProtoStruct do_command(const viam::sdk::ProtoStruct& command) override;
    viam::sdk::ProtoStruct get_status() override;
    static viam::sdk::Model model;

   private:
    std::shared_ptr<ob::Context> ob_ctx_;
};
}  // namespace discovery
