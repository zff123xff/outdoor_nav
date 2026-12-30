// Match the single-level namespace accepted by the ROS Operator launch.
export function isRobotNamespace(value: unknown): value is string {
  return typeof value === "string" && /^[A-Za-z][A-Za-z0-9_]*$/.test(value);
}

export function managerNamespaces(topicNames: readonly string[]): string[] {
  const names = new Set<string>();
  for (const topic of topicNames) {
    const match = /^\/([A-Za-z][A-Za-z0-9_]*)\/manager\/status$/.exec(topic);
    if (match?.[1]) names.add(match[1]);
  }
  return [...names].sort();
}

export function uniqueManagerNamespace(topicNames: readonly string[]): string | undefined {
  const names = managerNamespaces(topicNames);
  return names.length === 1 ? names[0] : undefined;
}

// Aliases are visualization-only. Two-component prefix cannot be mistaken
// for a real single-level robot namespace by managerNamespaces().
export const VIEW_PREFIX = "/outdoor_nav/view";
export function robotViewAliases(topicNames: readonly string[]): {name:string;sourceTopicName:string}[] {
  const ns = uniqueManagerNamespace(topicNames);
  if (!ns) return [];
  const prefix = "/" + ns + "/";
  const originals = new Set(topicNames);
  return [...originals].flatMap(sourceTopicName => {
    if (!sourceTopicName.startsWith(prefix)) return [];
    const suffix = sourceTopicName.slice(prefix.length);
    if (suffix.startsWith("operator/pick_")) return []; // never alias writable topics
    const name = VIEW_PREFIX + "/" + suffix;
    return originals.has(name) ? [] : [{name,sourceTopicName}];
  });
}
