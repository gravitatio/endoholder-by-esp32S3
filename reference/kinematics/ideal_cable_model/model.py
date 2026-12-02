"""Ideal four-cable spherical mechanism; lengths and coordinates are in mm.

Cable order: +x, +y, -x, -y.  This is a kinematic reference model,
not a motor controller or a guarantee of positive cable tensions.
"""
from dataclasses import dataclass
import json
import math


@dataclass(frozen=True)
class CableSphereModel:
    R: float = 68.90
    r: float = 8.77
    h: float = 95.75
    L: float = 144.00

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.R,self.r,self.h,self.L)):
            raise ValueError('All dimensions must be finite')
        if not (0 < self.r < self.R < self.L and self.h > 0 and self.h != self.L):
            raise ValueError('This model requires 0 < r < R < L, h > 0 and h != L')
        if not math.isfinite(self.k) or abs(self.k) <= 1e-6:
            raise ValueError('Degenerate geometry: R-r*h/L is zero')

    @property
    def k(self):
        return self.R - self.r*self.h/self.L

    @property
    def theta_max(self):
        """Projection, frame axis and same-side clearance from the anchor plane."""
        radius=math.hypot(self.L,self.r)
        delta=math.atan2(self.r,self.L)
        projection=math.asin(self.R/radius)-delta
        cone=math.atan2(self.R,self.h)
        plane=math.pi/2
        if self.L > self.h:
            plane=math.acos(self.h/radius)-delta
        elif self.h < radius:
            # First crossing of L*cos(theta)+r*sin(theta)=h; never skip
            # the forbidden interval to reach a disconnected valid region.
            plane=delta-math.acos(self.h/radius)
        return min(projection,cone,plane)

    @property
    def rho_max(self):
        return self.L*math.sin(self.theta_max)

    def center(self,x,y):
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError('Coordinates must be finite')
        if math.hypot(x,y) > self.rho_max+1e-9:
            raise ValueError('Requested center is outside the geometric workspace')
        return (x,y,math.sqrt(self.L*self.L-x*x-y*y))

    def rotation(self,x,y):
        x,y,z=self.center(x,y)
        u,v,w=x/self.L,y/self.L,z/self.L
        return ((1-u*u/(1+w),-u*v/(1+w),u),
                (-u*v/(1+w),1-v*v/(1+w),v),
                (-u,-v,w))

    def attachments(self,x,y):
        C=self.center(x,y); Q=self.rotation(x,y)
        directions=((1,0),(0,1),(-1,0),(0,-1))
        A=tuple((self.R*ex,self.R*ey,self.h) for ex,ey in directions)
        B=tuple(tuple(C[j]+self.r*(Q[j][0]*ex+Q[j][1]*ey) for j in range(3))
                for ex,ey in directions)
        return A,B

    def inverse(self,x,y):
        """Return four compatible taut geometric lengths for a target (x,y)."""
        x,y,z=self.center(x,y)
        base=(self.L-self.h)**2+(self.R-self.r)**2+2*self.h*(x*x+y*y)/(self.L+z)
        gamma=2*self.R*self.r/(self.L*(self.L+z))
        sq=(base+gamma*x*x-2*self.k*x,
            base+gamma*y*y-2*self.k*y,
            base+gamma*x*x+2*self.k*x,
            base+gamma*y*y+2*self.k*y)
        if min(sq)<=0:
            raise ValueError('Degenerate nonpositive cable length')
        return tuple(math.sqrt(v) for v in sq)

    def forward(self,lengths,tolerance_mm=1e-7):
        """Exact reconstruction; reject inconsistent lengths instead of fitting noise."""
        lengths=tuple(lengths)
        if len(lengths)!=4 or not all(math.isfinite(v) and v>0 for v in lengths):
            raise ValueError('Exactly four positive finite lengths are required')
        if not (math.isfinite(tolerance_mm) and tolerance_mm>0):
            raise ValueError('Tolerance must be positive and finite')
        s=tuple(v*v for v in lengths)
        x=(s[2]-s[0])/(4*self.k)
        y=(s[3]-s[1])/(4*self.k)
        S=self.L*self.L+self.h*self.h+self.R*self.R+self.r*self.r-self.R*self.r
        z=(S-sum(s)/4)/(2*self.h+self.R*self.r/self.L)
        expected_center=self.center(x,y)
        if z<=0 or abs(z-expected_center[2])>tolerance_mm:
            raise ValueError('Cable lengths are incompatible with the spherical constraint')
        fitted=self.inverse(x,y)
        if max(abs(a-b) for a,b in zip(lengths,fitted))>tolerance_mm:
            raise ValueError('Cable lengths violate the rigid platform constraints')
        return x,y,z

    def jacobian(self,x,y):
        """Return 4-by-2 J with cable velocities = J @ [xdot,ydot]."""
        x,y,z=self.center(x,y)
        lengths=self.inverse(x,y)
        gamma=2*self.R*self.r/(self.L*(self.L+z))
        rows=[]
        for length,(ex,ey) in zip(lengths,((1,0),(0,1),(-1,0),(0,-1))):
            m=ex*x+ey*y
            radial=2*self.h/z+gamma*m*m/(z*(self.L+z))
            along=2*gamma*m-2*self.k
            rows.append(((radial*x+along*ex)/(2*length),
                         (radial*y+along*ey)/(2*length)))
        return tuple(rows)


if __name__=='__main__':
    m=CableSphereModel()
    lengths=m.inverse(20.0,10.0)
    print(json.dumps({'units':'mm','cable_order':['+x','+y','-x','-y'],
                      'center':m.center(20.0,10.0),'lengths':lengths,
                      'reconstructed_center':m.forward(lengths),
                      'theta_limit_deg':math.degrees(m.theta_max),
                      'center_radius_limit':m.rho_max},indent=2))
