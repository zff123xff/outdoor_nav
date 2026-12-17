import type { ExtensionContext } from "@foxglove/extension";
import { initOutdoorNavStudioPanel } from "./OutdoorNavStudioPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "outdoor-nav-studio",
    initPanel: initOutdoorNavStudioPanel,
  });
}
