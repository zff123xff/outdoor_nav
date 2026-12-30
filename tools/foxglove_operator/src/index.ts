import type { ExtensionContext } from "@foxglove/extension";
import { initOutdoorNavStudioPanel } from "./OutdoorNavStudioPanel";
import { initRuntimeLogPanel } from "./RuntimeLogPanel";
import { robotViewAliases } from "./robotNamespace";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerTopicAliases(({topics})=>robotViewAliases(topics.map(topic=>topic.name)));
  extensionContext.registerPanel({
    name: "outdoor-nav-studio",
    initPanel: initOutdoorNavStudioPanel,
  });
  extensionContext.registerPanel({
    name: "runtime-logs",
    initPanel: initRuntimeLogPanel,
  });
}

