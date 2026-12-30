#include "robot/board/factory/board_resolver.h"

#include "absl/status/status.h"
#include "absl/strings/str_cat.h"

namespace robot::board {

absl::StatusOr<const Board*> ResolveBoardConfig(
    const google::protobuf::RepeatedPtrField<Board>& boards,
    absl::string_view owner,
    absl::string_view board_name) {
  if (board_name.empty())
    return absl::InvalidArgumentError(absl::StrCat(owner, " has no board_name."));
  const Board* found = nullptr;
  for (const auto& b : boards) {
    if (b.name() != board_name) continue;
    if (found) return absl::InvalidArgumentError("Duplicate board name");
    found = &b;
  }
  if (!found)
    return absl::NotFoundError(absl::StrCat(owner, " references missing board '", board_name, "'"));
  return found;
}

absl::StatusOr<ResolvedChannelConfig> ResolveChannelConfig(
    const google::protobuf::RepeatedPtrField<robot::board::Board>& boards,
    absl::string_view owner,
    absl::string_view board_name,
    uint32_t channel_index) {
  if (board_name.empty()) {
    return absl::InvalidArgumentError(absl::StrCat(owner, " has no board_name."));
  }

  for (const auto& board : boards) {
    if (board.name() == board_name) return ResolveChannelConfig(board, owner, channel_index);
  }
  return absl::NotFoundError(absl::StrCat(
      owner, " references board '", board_name, "' but no boards{} entry declares that name."));
}

absl::StatusOr<ResolvedChannelConfig> ResolveChannelConfig(const Board& board,
                                                           absl::string_view owner,
                                                           uint32_t channel_index) {
  for (const auto& channel : board.channels()) {
    if (channel.index() == channel_index)
      return ResolvedChannelConfig{.board = &board, .channel = &channel};
  }
  return absl::NotFoundError(absl::StrCat(owner,
                                          " uses channel ",
                                          channel_index,
                                          " but board '",
                                          board.name(),
                                          "' does not declare it."));
}

}  // namespace robot::board
