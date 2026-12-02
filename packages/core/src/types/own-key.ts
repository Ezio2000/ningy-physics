/** Own-property check available on embedded JavaScript hosts predating Object.hasOwn. */
export function hasOwnKey(object: object, key: PropertyKey): boolean {
  return Object.prototype.hasOwnProperty.call(object, key);
}
