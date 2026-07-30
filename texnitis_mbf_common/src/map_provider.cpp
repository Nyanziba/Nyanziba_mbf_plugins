// Copyright 2026 Nyanziba
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


// MapProvider の実装。node ポインタごとにシングルトンを保持し、
// /map を 1 度だけ購読してその shared_ptr を全プラグインで共有する。

#include "texnitis_mbf_common/map_provider.hpp"

#include <utility>

namespace texnitis::mbf_common {

namespace {

/// node のポインタアドレスを weak_ptr テーブルのキーにする。
/// node が破棄されると entry の weak_ptr が expire し、次回 get()
/// 呼び出し時にエントリが置き換わる。
struct Registry {
    std::mutex                                                            mutex;
    std::unordered_map<rclcpp::Node *, std::weak_ptr<MapProvider>>        table;
};

Registry &registry () {
    static Registry r;
    return r;
}

}  // namespace

std::shared_ptr<MapProvider>
MapProvider::get (const rclcpp::Node::SharedPtr &node) {
    if (!node) {
        return nullptr;
    }
    auto &reg = registry ();
    std::lock_guard<std::mutex> guard (reg.mutex);
    auto &entry = reg.table[node.get ()];
    if (auto live = entry.lock ()) {
        return live;
    }
    auto provider = std::shared_ptr<MapProvider> (new MapProvider (node));
    entry         = provider;
    return provider;
}

void MapProvider::subscribe (const std::string &topic, size_t qos_depth) {
    {
        std::shared_lock<std::shared_mutex> read (mutex_);
        if (subs_.find (topic) != subs_.end ()) {
            return;
        }
    }

    Subscription sub;
    auto qos = rclcpp::QoS (rclcpp::KeepLast (qos_depth)).reliable ().transient_local ();
    sub.sub = node_->create_subscription<OccupancyGrid> (
        topic, qos,
        [this, topic] (OccupancyGrid::ConstSharedPtr msg) {
            std::unique_lock<std::shared_mutex> write (mutex_);
            auto it = subs_.find (topic);
            if (it == subs_.end ()) {
                return;
            }
            it->second.latest = msg;
        });

    std::unique_lock<std::shared_mutex> write (mutex_);
    subs_.emplace (topic, std::move (sub));
}

MapProvider::OccupancyGridPtr
MapProvider::latest (const std::string &topic) const {
    std::shared_lock<std::shared_mutex> read (mutex_);
    auto it = subs_.find (topic);
    if (it == subs_.end ()) {
        return nullptr;
    }
    return it->second.latest;
}

std::vector<std::string> MapProvider::subscribedTopics () const {
    std::shared_lock<std::shared_mutex> read (mutex_);
    std::vector<std::string> out;
    out.reserve (subs_.size ());
    for (const auto &kv : subs_) {
        out.push_back (kv.first);
    }
    return out;
}

}  // namespace texnitis::mbf_common
