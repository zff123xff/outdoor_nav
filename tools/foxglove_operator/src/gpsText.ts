// Transport the string as ASCII JSON so ROS/CDR string byte counts cannot
// depend on the UTF-16 length of Chinese text or surrogate pairs.
export function encodeGpsJson(value: unknown): string {
  return JSON.stringify(value).replace(/[\u007f-\uffff]/g, ch =>
    "\\u" + ch.charCodeAt(0).toString(16).padStart(4, "0"));
}

export function encodeGpsNote(note: string): string { return encodeGpsJson(note); }
