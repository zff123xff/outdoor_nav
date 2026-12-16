// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#ifndef NAV2_CORE__COMMAND_REJECTION_AWARE_CONTROLLER_HPP_
#define NAV2_CORE__COMMAND_REJECTION_AWARE_CONTROLLER_HPP_
namespace nav2_core
{
// Optional interface, deliberately separate from Controller's vtable.
// Called synchronously on the control thread after a computed command is
// rejected. Implementations must not block or throw; defer cleanup.
class CommandRejectionAwareController
{
public:
  virtual ~CommandRejectionAwareController() = default;
  virtual void notifyCommandRejected() noexcept = 0;
};
}  // namespace nav2_core
#endif
