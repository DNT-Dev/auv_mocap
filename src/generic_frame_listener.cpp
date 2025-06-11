#include "ros/node_handle.h"
#include <optional>
#include <string>
#include <unordered_map>

template <typename Msg>
class GenericFrameListener {
    GenericFrameListener(ros::NodeHandle nh, std::string_view topic_name) {
        sub_ = nh.subscribe(topic_name.data(), 10, &GenericFrameListener::callback);
    }

    std::optional<Msg> lookup(const std::string_view parent, const std::string_view child) {
        std::string message_id = std::string(parent) + "->" + std::string(child);
        auto it = message_history_map_.find(message_id);
        if (it != message_history_map_.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    private:
    ros::Subscriber sub_;
    std::unordered_map<std::string, std::string> message_history_map_;
    void callback(const typename Msg::ConstPtr &msg) {
        std::string message_id = msg->header.frame_id + "->" + msg->child_frame_id;
        message_history_map_[message_id] = msg->data;
    }
};