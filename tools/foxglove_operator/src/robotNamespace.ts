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
