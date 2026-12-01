// The camera lab's catalog fixture. Pure module: no three, no DOM.
// The camera stream's catalog derives the pin cameras' heights from the vehicle's catch pin height
// (docs/protocol/camera_stream.md); the fixture stores those two as offsets from it.

// Returns catalog entries in the protocol's camera object form for a vehicle whose catch pins are
// pinHeight [m] above the base. Does not modify the fixture.
export function resolveCatalog(fixture, pinHeight) {
  if (!Number.isFinite(pinHeight)) throw new Error('catch pin height missing from hello.tower');
  return fixture.cameras.map((entry) => {
    const { fromPinHeight, ...camera } = entry;
    if (!fromPinHeight) return camera;
    camera.position = [entry.position[0], entry.position[1], entry.position[2] + pinHeight];
    camera.target = [entry.target[0], entry.target[1], entry.target[2] + pinHeight];
    return camera;
  });
}
