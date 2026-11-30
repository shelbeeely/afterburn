/* Earth gravity in ECI: point mass plus the J2 zonal term (EGM-class constants). */
export const MU=3.986004418e14,J2=1.08262668e-3,R_EQ=6378137;
export function gravity(r){const x=r[0],y=r[1],z=r[2],r2=x*x+y*y+z*z,rn=Math.sqrt(r2),k=-MU/(r2*rn),zr2=z*z/r2,j=1.5*J2*R_EQ*R_EQ/r2;return [k*x*(1+j*(1-5*zr2)),k*y*(1+j*(1-5*zr2)),k*z*(1+j*(3-5*zr2))];}
/* Potential energy per unit mass consistent with gravity() (used for conservation checks). */
export function potential(r){const r2=r[0]*r[0]+r[1]*r[1]+r[2]*r[2],rn=Math.sqrt(r2),sinLat2=r[2]*r[2]/r2;return -MU/rn*(1-J2*(R_EQ*R_EQ/r2)*(1.5*sinLat2-.5));}
