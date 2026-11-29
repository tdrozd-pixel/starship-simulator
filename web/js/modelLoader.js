// Loads a GLB vehicle model. The glTF loader is imported on demand: if it is not vendored, or the model
// cannot be fetched or parsed, the caller keeps the procedural vehicle.

// Resolves to the model's root Object3D; rejects with an Error.
export async function loadModel(url) {
  const { GLTFLoader } = await import('three/addons/loaders/GLTFLoader.js');
  const gltf = await new GLTFLoader().loadAsync(url);
  return gltf.scene;
}
