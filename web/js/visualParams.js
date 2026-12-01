// Visual-only parameters. Nothing here feeds physics.
// Every vehicle number says where it came from: "public figure" or "estimate".

export const VISUAL = Object.freeze({
  shipDiameter: 9.0, // [m] public figure
  shipHeight: 52.0, // [m] public figure, approximate Ship height
  // Flaps of the procedural fallback Ship only (the GLB has its own): flat plates hinged on the cylinder.
  // [m], forward then aft. Estimates, roughly the aero plan's areas (16.5 and 31.7 m^2 each) and load heights.
  fallbackFlapSpan: Object.freeze([3.42, 3.2]), // hinge to outboard edge
  fallbackFlapChord: Object.freeze([4.82, 10.0]), // along the vehicle axis
  fallbackFlapCenterHeight: Object.freeze([44.35, 5.2]), // above the base
  fallbackFlapThickness: 0.3,
  plumeRadiusSl: 0.85, // [m] estimate (SL nozzle exit 1.3 m, drawn a little wider)
  plumeRadiusRvac: 1.5, // [m] estimate (RVac nozzle exit 2.4 m, drawn a little wider)
  nozzleExitRadiusSl: 0.65, // [m] estimate, HopperParams nozzleExitDiameter / 2
  nozzleExitRadiusRvac: 1.2, // [m] estimate, HopperParams rvacNozzleExitDiameter / 2
  plumeMaxLength: 40.0, // [m] visual estimate
  plumeMinOpacity: 0.25, // style
  plumeMaxOpacity: 0.85, // style
  padRadius: 20.0, // [m] placeholder
  poleOffsetEast: 30.0, // [m] placeholder
  poleHeight: 100.0, // [m] placeholder
  tickSpacing: 10.0, // [m] placeholder
  pinRadius: 0.25, // [m] visual, per the catch plan
  // Daylight sun, a visual choice: it is not derived from the sim epoch (TODO(phase 10, item 6): take it
  // from the ephemeris module). From the west-southwest, behind the ground cameras west of the pad.
  sunAzimuthDeg: 232.0, // [deg] clockwise from north, style
  sunElevationDeg: 40.0, // [deg] style
  sunColor: 0xfff1e0, // style
  sunIntensity: 3.6, // [three.js irradiance units] style, balanced against the sky
  siteAltitude: 4.0, // [m above mean sea level] estimate (HopperParams LaunchSite)
  exposure: 0.95, // tone mapping exposure of the direct render path, style
  // Sky and haze, linear RGB radiance. Style, chosen to look like a clear coastal day.
  skyZenith: Object.freeze([0.10, 0.23, 0.55]),
  skyHorizon: Object.freeze([0.50, 0.62, 0.76]),
  // Lower hemisphere of the environment light: sunlit sand and concrete (albedo about 0.35 under this sun
  // and sky). It is what lights the engine bay while the engines are off.
  groundBounce: Object.freeze([0.30, 0.26, 0.20]),
  hazeExtinction: 1.2e-4, // [1/m] estimate: about 33 km visibility
  // The ground fades fully into the haze between these fractions of a camera's far distance, so the far
  // clip never shows as an edge.
  hazeFadeStart: 0.62,
  hazeFadeEnd: 0.94,
  // Sun shadow map, fitted to each view (sceneMath.js, camera/pose.js)
  shadowMapSize: 2048, // [px]
  shadowDepth: 700.0, // [m] light camera distance up and down the sun ray from the box centre
  // Light cast by the running engines' plumes on the vehicle, pad and tower. Visual estimate.
  plumeLightColor: 0xe4d4ee, // pale violet white, near the effects plume's colour, visual estimate
  plumeLightPerEngine: 65.0, // [cd] visual estimate at full throttle
  plumeLightBelow: 3.0, // [m] below the vehicle base
  plumeLightClearance: 0.6, // [m] kept above the ground
  plumeLightRange: 220.0, // [m]
  // Skylight left deep inside the aft skirt, as a fraction of open sky. Visual estimate (stands in for
  // ambient occlusion).
  skirtSkyVisibility: 0.45,
  skirtDepth: 4.2, // [m] above the base where the occlusion is deepest
  skirtRadius: 4.42, // [m] surfaces inside this radius (or back faces) are inside the skirt
  fovDeg: 45, // style
  defaultCamPos: Object.freeze([80, -110, 35]), // sim ENU [m] (east, north, up), style
  near: 0.5, // [m]
  far: 30000, // [m]
  // Skylight on level ground: irradiance from the sky over pi, linear RGB, matched to the sky above.
  groundSkyFill: Object.freeze([0.26, 0.36, 0.54]),
  // Ground. The placeholder soil is used where no imagery was fetched (groundImagery.js).
  soilColor: 0x8a7a5c,
  seaColor: 0x50706c, // flat plane beyond the imagery
  seaScale: 15, // times the 4 km placeholder ground
  imageryGain: 0.66, // aerial imagery already contains sunlight, so it is dimmed before relighting; style
  imageryContrast: 1.22, // exponent on the imagery's luminance about the pivot, style
  imageryContrastPivot: 0.22, // [linear] luminance the contrast leaves unchanged, style
  imagerySaturation: 1.15, // style
  imagerySupersampleRatio: 14.0, // pixel footprint length / width beyond which extra imagery samples are taken
  // Procedural ground detail (groundDetail.js), visual estimates. Strengths are relative albedo changes.
  groundGrain: Object.freeze({ soil: 0.3, imagery: 0.3, concrete: 0.13 }),
  groundScrub: 0.5, // darkening by patches of low vegetation on soil
  groundDetailTile: 11.0, // [m] size of the fine repeat (2 cm texels)
  groundPatchTile: 83.0, // [m] size of the coarse repeat
  groundDetailAnisotropy: 16,
  // Concrete pad apron, sim ENU [m]. Visual estimate, not surveyed site geometry.
  apron: Object.freeze({ east: Object.freeze([-62, 92]), north: Object.freeze([-52, 40]) }),
  apronShoulder: 7.0, // [m] ragged gravel band around the concrete, visual estimate
  apronPixelsPerMetre: 13.3, // texture resolution (about 2048 px across)
  apronSlab: 6.0, // [m] expansion joint spacing, visual estimate
  liftoffMarkEast: -30.0, // [m] HopperParams LaunchSite startEast (placeholder)
  liftoffMarkNorth: -20.0, // [m] HopperParams LaunchSite startNorth (placeholder)
  pixelRatioCap: 2,
  // Built-in recorder (see recorder.js)
  recordBitsPerPixel: 0.1, // [bit/px/frame] style: ~12 Mbit/s at 1080p60
  recordMemoryWarnBytes: 1e9, // [B] recordings are held in memory until saved
  // Interpolation constants (see interpolator.js)
  interpDelaySnapshots: 2.5, // snapshots of render delay
  bufferSeconds: 2.0, // [s] sim time kept
  offsetWindowSeconds: 3.0, // [s] wall window for min-delay clock offset
  staleSeconds: 3.0, // [s] without any message before STALE
});
