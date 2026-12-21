import type { ExtensionContext } from "@foxglove/extension";
import { initOutdoorNavStudioPanel } from "./OutdoorNavStudioPanel";
import { initRuntimeLogPanel } from "./RuntimeLogPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "outdoor-nav-studio",
    initPanel: initOutdoorNavStudioPanel,
  });
  extensionContext.registerPanel({
    name: "runtime-logs",
    initPanel: initRuntimeLogPanel,
  });
}

