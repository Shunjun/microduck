// Asset version check, not a security boundary. Works on plain HTTP board pages
// where WebCrypto is unavailable, as well as the secure local editor.
const table = Uint32Array.from({length:256}, (_, value) => {
  for (let i=0;i<8;i++) value = value & 1 ? 0xedb88320 ^ (value >>> 1) : value >>> 1
  return value >>> 0
})
export function modelFingerprint(buffer) {
  let value = 0xffffffff
  for (const byte of new Uint8Array(buffer)) value = (value >>> 8) ^ table[(value ^ byte) & 255]
  return ((value ^ 0xffffffff) >>> 0).toString(16).padStart(8,'0')
}
