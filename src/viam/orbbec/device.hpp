#pragma once

#include <viam/orbbec/model_config.hpp>
#include <viam/orbbec/ob_device.hpp>
#include <viam/orbbec/resource_config.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace ob {

class FrameSet;

}  // namespace ob

namespace orbbec {

class Playback;

/// One camera, identified by its serial number. It exists from the first time the camera is seen
/// until the module exits, including while the camera is unplugged.
class Device {
   public:
    Device(std::string serial, std::shared_ptr<Playback> playback);
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    const std::string& serial() const;

    /// The most recent frame set the camera delivered, or null if none has arrived since the
    /// last clearFrame(). Does not take the lock that withLock holds.
    std::shared_ptr<ob::FrameSet> latestFrame();

    void clearFrame();

    /// Access to the camera's SDK state. Only exists inside withLock, so the mutex is always held.
    class Locked {
       public:
        /// False while the camera is unplugged. ob() is null then, and configure() and start() throw.
        bool connected() const;

        std::unique_ptr<ViamOBDevice>& ob();

        /// What the camera resource configured for this serial number asked for. Empty when there
        /// is no such resource. While it is set, the camera is started again whenever it is plugged in.
        std::optional<ObResourceConfig>& resourceConfig();

        /// Replaces the SDK state with a fresh one for dev, as after a plug event. The pipeline
        /// is not configured or started.
        void attach(std::shared_ptr<ob::Device> dev);

        void detach();

        /// Builds the pipeline and picks stream profiles that fit resourceConfig. Throws if none do.
        void configure(const OrbbecModelConfig& modelConfig, const ObResourceConfig& resourceConfig);

        /// Starts streaming. Throws if the camera is already streaming.
        void start();

        /// Stops streaming. Does not throw if the camera is unplugged or was not streaming.
        void stop();

        /// The callback to pass to ob::Pipeline::start so that frames reach this device.
        std::function<void(std::shared_ptr<ob::FrameSet>)> frameCallback();

       private:
        friend class Device;

        explicit Locked(Device& device) : device_(device) {}

        Device& device_;
    };

    /// Runs fn(Locked&) with this camera's mutex held and returns its result. Throws
    /// std::logic_error, rather than deadlocking, if fn is already running on this thread.
    template <typename F>
    decltype(auto) withLock(F&& fn) {
        const std::thread::id self = std::this_thread::get_id();
        if (owner_.load() == self) {
            throw std::logic_error("Device::withLock re-entered on device " + serial_);
        }
        const std::lock_guard<std::mutex> lock(mu_);
        owner_.store(self);
        const OwnerReset reset{owner_};
        Locked locked(*this);
        return std::forward<F>(fn)(locked);
    }

   private:
    struct OwnerReset {
        std::atomic<std::thread::id>& owner;
        ~OwnerReset() {
            owner.store(std::thread::id{});
        }
    };

    void storeFrame(const std::shared_ptr<ob::FrameSet>& frameSet);

    const std::string serial_;
    const std::shared_ptr<Playback> playback_;
    // Never held while taking mu_. The SDK's frame thread takes it, and stopping a pipeline under
    // mu_ may wait for that thread.
    std::mutex frame_mu_;
    std::shared_ptr<ob::FrameSet> latest_frame_;
    std::mutex mu_;
    std::atomic<std::thread::id> owner_{};
    std::optional<ObResourceConfig> resource_config_;
    // Declared last so that it is destroyed first. Destroying it stops the pipeline, and until
    // then the SDK may still call frameCallback, which uses the members above.
    std::unique_ptr<ViamOBDevice> ob_;
};

}  // namespace orbbec
