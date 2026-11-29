export async function fetchGzipAsset(url, unavailableMessage) {
 const response = await fetch(url);
 if (!response.ok) throw new Error(unavailableMessage);

 const bytes = new Uint8Array(await response.arrayBuffer());
 // Some hosts send Content-Encoding: gzip, so fetch may already have decoded it.
 if (bytes[0] !== 0x1f || bytes[1] !== 0x8b) return bytes;

 if (typeof DecompressionStream === 'undefined') {
  const {gunzipSync} = await import('./vendor/fflate.module.js');
  return gunzipSync(bytes);
 }

 const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
 return new Uint8Array(await new Response(stream).arrayBuffer());
}
