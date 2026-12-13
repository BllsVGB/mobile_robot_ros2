"""Sensor-based steering. Angles are positive to the robot's left."""
import numpy as np

# Geometry and navigation settings (SI units).
WHEEL_RADIUS = .10
WHEEL_SEPARATION = .65
LIDAR_X, LIDAR_Y = .125, 0.  # relative to drive axle
MAX_RANGE = 10.
MIN_RANGE = .079
PREDICTION_TIME = 1.1
TURN_MARGIN = .035
DRIVE_MARGIN = .18
STEERING_GAIN = 1.65
CAMERA_WEIGHT = 0.


def scan_valid(angles, ranges):
    angles, ranges = np.asarray(angles), np.asarray(ranges)
    if angles.ndim != 1 or angles.shape != ranges.shape or not np.all(np.isfinite(angles)):
        return False
    front = abs(angles) < .30
    valid = (ranges >= MIN_RANGE) & (ranges <= MAX_RANGE)
    return bool(front.sum() >= 20 and valid[front].mean() >= .8)


def scan_points(angles, ranges):
    angles, ranges = np.asarray(angles), np.asarray(ranges)
    valid = np.isfinite(ranges) & (ranges >= MIN_RANGE) & (ranges < 9.98)
    a, r = angles[valid], ranges[valid]
    return np.column_stack((LIDAR_X + r*np.cos(a), LIDAR_Y + r*np.sin(a)))


def camera_heading(frame):
    import cv2
    height, width = frame.shape[:2]
    band = frame[int(.40 * height):int(.68 * height)]
    hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 60, 18), (12, 255, 255))
    mask |= cv2.inRange(hsv, (165, 60, 18), (179, 255, 255))
    density = np.array([part.mean() / 255 for part in np.array_split(mask, 9, axis=1)])
    weights = (1 - density) ** 3
    if density.max() - density.min() < .08:
        return 0., 0.
    return float(np.average(np.linspace(.48, -.48, 9), weights=weights + .001)), float(np.ptp(density))


def wall_fit(p):
    # Generate candidate lines from pairs of sampled points.
    if len(p) < 8:
        return None
    sampled = p[::max(1, len(p)//32)]
    dx = sampled[:, 0, None] - sampled[None, :, 0]
    dy = sampled[:, 1, None] - sampled[None, :, 1]
    i, j = np.where((abs(dx) > .35) & (abs(dy) < .9*abs(dx)))
    if len(i) < 5:
        return None
    slopes = dy[i, j] / dx[i, j]
    offsets = sampled[i, 1] - slopes*sampled[i, 0]
    # Select the line supported by the most measurements.
    errors = abs(p[:, 1] - slopes[:, None]*p[:, 0] - offsets[:, None])
    counts = (errors < .065).sum(axis=1)
    inliers = errors[counts.argmax()] < .065
    if counts.max() < 8 or np.ptp(p[inliers, 0]) < .4:
        return None
    slope, offset = np.polyfit(p[inliers, 0], p[inliers, 1], 1)
    distance = -offset / np.hypot(1, slope)
    return (np.arctan(slope), distance) if .15 < distance < 5 else None


def clearance(p,v,w):
    if not len(p): return 10.
    t=np.linspace(0,PREDICTION_TIME,9); h=t*w
    x=t*v if abs(w)<1e-6 else v/w*np.sin(h)
    y=np.zeros_like(t) if abs(w)<1e-6 else v/w*(1-np.cos(h))
    dx=p[:,0]-x[:,None]; dy=p[:,1]-y[:,None]
    a=np.cos(h[:,None])*dx+np.sin(h[:,None])*dy
    b=-np.sin(h[:,None])*dx+np.cos(h[:,None])*dy
    return float(np.hypot(np.maximum(np.maximum(-.45-a,a-.15),0),np.maximum(abs(b)-.36,0)).min())


class Steering:
    def __init__(self):
        self.turning=False
        self.mode='STRAIGHT'
        self.desired=1.0
        self.corner_depth=1.15
    def command(self,angles,ranges,camera_angle,confidence):
        angles=np.asarray(angles); ranges=np.asarray(ranges)
        if not scan_valid(angles, ranges):
            self.mode = 'WAIT_SCAN'
            return 0., 0.
        p = scan_points(angles, ranges)
        x, y = p.T
        room = float(np.min(x[(x > .05) & (abs(y) < .40)], initial=10.))
        right=wall_fit(p[(y<-.30)&(x>-.10)&(x<4.)]); left=wall_fit(p[(y>.30)&(x>-.10)&(x<3.)]*[1,-1])
        # Estimate the next corridor width from the transverse inner fence and outer end wall.
        # Remember this observation after the inner fence passes out of view.
        if not self.turning and right is not None and abs(right[0])<.18 and 1.3<room<6.0:
            theta=right[0]; xx=x*np.cos(theta)+y*np.sin(theta); yy=-x*np.sin(theta)+y*np.cos(theta)
            end=xx[(abs(yy)<.40)&(xx>.05)]
            if len(end)>5:
                outer=float(np.median(end))
                q=np.column_stack((yy,-xx)); q=q[(yy>.45)&(xx>.15)&(xx<outer-.8)]
                cross=wall_fit(q)
                if cross is not None and abs(cross[0])<.18:
                    width=outer-cross[1]
                    if 1.6<width<4.6:
                        self.corner_depth=float(np.clip(width/2.+.12,1.24,2.12))
        if room<self.corner_depth: self.turning=True
        if self.turning:
            if room>2.2 and right is not None and abs(right[0])<.10:
                self.turning=False
                self.desired=1.0
                self.corner_depth=1.15
            else:
                self.mode='TURN'; w=1.10
                if room>1.8 and right is not None and right[0]>-.15: w=float(np.clip(2.2*right[0],.30,1.10))
                if clearance(p, 0., w) < TURN_MARGIN:
                    self.mode = 'TURN_NEAR_WALL'
                    w = .40
                    if clearance(p, 0., w) < TURN_MARGIN:
                        self.mode = 'BLOCKED'
                        return 0., 0.
                return 0.,w
        self.mode='STRAIGHT'; target=0.
        if room>3.5 and right is not None and left is not None and abs(right[0]+left[0])<.20:
            self.desired=float(np.clip((right[1]+left[1])/2., .90,2.3))
        if right is not None: target=right[0]+np.clip(.65*(self.desired-right[1]),-.42,.42)
        elif left is not None: target=-left[0]+np.clip(.65*(left[1]-.90),-.35,.35)
        visual=float(np.clip(confidence,0,1)*np.clip(camera_angle,-.48,.48)); target+=CAMERA_WEIGHT*visual
        if left is not None and left[1]<.69: target=min(target,-.35*(.69-left[1])-.035)
        if right is not None and right[1]<.69: target=max(target,.65*(.69-right[1])+.12)
        w=float(np.clip(STEERING_GAIN*target,-.72,.72)); v=min(1.40,max(.12,1.0*(room-self.corner_depth+.12)))/(1+.3*abs(w)+.2*abs(visual))
        if clearance(p,v,w)<DRIVE_MARGIN:
            cand=[]
            for vv in (v,.25,.12,0.):
                for ww in (w,0.,-.45,.45,-.75,.75):
                    if vv>v+.001: continue
                    c=clearance(p,vv,ww)
                    if c>=.16: cand.append((2*vv-abs(ww-w)*.45+.35*min(c,.4),vv,ww))
            if cand:
                _,v,w=max(cand); self.mode='AVOID'
            else:
                self.mode='BLOCKED'; v=w=0.
        return float(v),float(w)


_default=Steering()
def command(angles,ranges,camera_angle,confidence):
    return _default.command(angles,ranges,camera_angle,confidence)


class StuckMonitor:
    """Stop on unchanged observations during a commanded manoeuvre.

    Reverse is intentionally disabled: the forward lidar cannot verify rear clearance.
    A latched stop requires an explicit node restart after inspection.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.reference = None
        self.since = 0.
        self.blocked = False

    def update(self, now, angles, ranges, v, w):
        if self.blocked:
            return 0., 0., 'STUCK_STOP'
        if not scan_valid(angles, ranges):
            self.reference = None
            return 0., 0., 'WAIT_SCAN'
        ranges = np.asarray(ranges)
        angles = np.asarray(angles)
        near = (abs(angles) < .55) & (ranges >= MIN_RANGE)
        p = scan_points(angles, ranges)
        close = bool((np.any(near) and np.percentile(ranges[near], 20) < 1.3)
                     or clearance(p, 0., 0.) < .20)
        moving = (v > .13 and close) or (abs(w) > .17 and len(p) >= 8)
        if not moving:
            self.reference = None
            return v, w, None
        if self.reference is None or self.reference.shape != ranges.shape:
            self.reference = ranges.copy()
            self.since = now
        elif now - self.since >= 5.0:
            valid = (ranges >= MIN_RANGE) & (ranges <= MAX_RANGE) & (self.reference >= MIN_RANGE) & (self.reference <= MAX_RANGE)
            observed = valid & ((ranges < 9.98) | (self.reference < 9.98))
            if observed.sum() >= 8:
                change = float(np.percentile(abs(ranges[observed] - self.reference[observed]), 80))
                if change < .010:
                    self.blocked = True
                    return 0., 0., 'STUCK_STOP'
            self.reference = ranges.copy()
            self.since = now
        return v, w, None


def wheels(speed, turn):
    half_track = WHEEL_SEPARATION / 2
    return [(speed-half_track*turn)/WHEEL_RADIUS,
            (speed+half_track*turn)/WHEEL_RADIUS]



class FinishDetector:
    """Approach the overhead board, then clear it using relative wheel travel."""
    def __init__(self):
        self.armed = self.finished = False
        self.clear_frames = self.hit_frames = self.lost_frames = 0
        self.brake_since = None
        self.score = 0.
        self.target = None
        self.travel = 0.
        self.passing = False
        self.last_seen = None

    def observe(self, frame, now):
        import cv2
        h, w = frame.shape[:2]
        roi = frame[:int(h*.60)]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (35, 75, 20), (90, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3,3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        self.score = 0.
        bottom = None
        for c in contours:
            x, y, cw, ch = cv2.boundingRect(c)
            area = cv2.contourArea(c)
            if cw >= .10*w and ch >= .012*h and cw >= 1.4*ch and area >= .55*cw*ch:
                score = area/(h*w)
                if score > self.score:
                    self.score, bottom = score, y+ch
        seen = self.score >= .002
        if self.finished or self.passing:
            return
        if not self.armed:
            self.clear_frames = 0 if seen else self.clear_frames + 1
            self.armed = self.clear_frames >= 15
            return
        self.hit_frames = self.hit_frames + 1 if seen else 0
        if self.hit_frames >= 3 and self.brake_since is None:
            self.brake_since = now
        if self.brake_since is None:
            return
        if seen:
            self.lost_frames = 0
            # Pinhole range from the lower edge of the overhead board.
            # Board bottom 2.5 m, camera approximately 0.35 m above road.
            focal = w/(2*np.tan(1.089/2))
            rise = h/2-bottom
            if rise > .08*h:
                self.target = self.travel + 2.15*focal/rise + .20
            self.last_seen = bottom/h
        else:
            self.lost_frames += 1
            if self.lost_frames >= 3:
                if self.last_seen is not None and self.last_seen < .16 and self.target is not None:
                    self.passing = True
                else:
                    # Lost sideways or transient false detection: reacquire.
                    self.brake_since = None
                    self.target = None
                    self.hit_frames = 0

    def advance(self, distance):
        self.travel += distance

    def limit(self, now):
        if self.finished:
            return 0.
        if self.passing and self.target is not None:
            remaining = self.target-self.travel
            if remaining <= 0.:
                self.finished = True
                return 0.
            return min(.55, max(.12, remaining))
        return .65 if self.brake_since is not None else 1.4
