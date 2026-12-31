#pragma once
#include "semantic_transport/store.hpp"

namespace semantic_transport {
// Versioned bounded JSON transport. It is intentionally outside the core.
// Decoding a batch checks syntax; the receiving Store checks geometry, epoch,
// ordering and TTL. Snapshot decoding checks every batch through the Store.
constexpr std::size_t batch_wire_limit = 1024 * 1024;
constexpr std::size_t snapshot_wire_limit = 16 * batch_wire_limit;
std::string encode_batch(const Batch &batch);
Batch decode_batch(const std::string &text);
std::string encode_snapshot(const Snapshot &snapshot);
Snapshot decode_snapshot(const std::string &text);
std::string encode_epoch(const MapEpoch &epoch);
MapEpoch decode_epoch(const std::string &text);
}  // namespace semantic_transport
