// Scene lighting balance shared by the live renderer and the plate calibration.
// Clear-sky photometry: diffuse sky light on a horizontal surface is roughly 15-20% of direct sun, and
// sunlit concrete is somewhat brighter than the horizon sky. The live scene previously had a strong
// hemisphere light on top of the sky environment map, so shadowed areas got more light than the
// sun gave lit ones (flat, low-contrast images). Now: the environment map (which matches the visible
// sky) is the sky fill, the hemisphere light is reduced to bounce/multiple-scatter fill, and the sun
// is raised so sunlit materials sit above the sky. Ratios are approximations, not measurements.
export const SUN_GAIN=1.6,AMBIENT_GAIN=.12;
export const LIVE_SUN=[3.2,3.2,1.5,3.2,.5].map(v=>v*SUN_GAIN); // per weather preset (dist/atmosphere.js order)
// Plate bakes (scripts/plates/bake-plates.py) light with a Blender sun of BAKE_SUN * (live sun / 3.2*SUN_GAIN).
// Blender sun strength and a Three.js directional light intensity are both irradiance at normal incidence
// with a Lambertian a/pi response, so plate radiance maps to live units by the ratio of the two suns.
export const BAKE_SUN=6.5;
export const PLATE_CALIBRATION=LIVE_SUN[1]/BAKE_SUN;
