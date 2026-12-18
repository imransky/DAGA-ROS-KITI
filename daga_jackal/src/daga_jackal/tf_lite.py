"""
tf_lite.py - the two TF jobs of this package in plain Python: send one transform, and read the
latest transform between two frames. No tf2_ros.

Why this exists: tf2_ros needs the compiled module tf2_py. ROS Noetic builds it for Python 3,
ROS Melodic only for Python 2, and the nodes of this package run under Python 3 on both. The
TF *protocol* is only messages (tf2_msgs/TFMessage on /tf and /tf_static), so the little that
this package needs is done here, and the SAME code runs in the simulation (Noetic) and on a
Jackal that still has Melodic. Nothing else in the TF world changes: move_base, RViz, the
Jackal's own EKF and robot_state_publisher keep using the normal tf2.

What it does NOT do (on purpose, nothing here needs it): no history and no interpolation.
lookup() gives the LATEST known transform. For one moving link (odom -> base_link) or a static
mount (base_link -> laser), the only two things the nodes ask for, that is exactly what tf2
gives for rospy.Time(0). Over a chain of SEVERAL moving links tf2 would interpolate all of them
to their newest common time; this module takes the newest of each. Do not use it for that.

Convention (same as tf2's lookup_transform(target, source, ...)): the result is the pose of the
`source` frame in the `target` frame, so  p_target = R * p_source + t.

The top part (maths + TransformTree) imports no ROS and is unit tested on its own; the bottom
part (TransformBroadcaster, TransformReader) is the thin ROS layer.
"""
import math
import threading
import time

IDENTITY = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)      # tx ty tz  qx qy qz qw
QUAT_NORM_TOL = 1e-2                                # the tolerance tf2 itself uses
MAX_DEPTH = 1000


class TransformError(Exception):
    """A frame is unknown, or the two frames are not connected (yet)."""


# ---------------------------------------------------------------------------- maths (no ROS)
def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotate(q, v):
    """v turned by the unit quaternion q (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * cross(q_xyz, v);  v' = v + w * t + cross(q_xyz, t)
    tx, ty, tz = 2.0 * (y * vz - z * vy), 2.0 * (z * vx - x * vz), 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def compose(a, b):
    """a: pose of frame B in frame A, b: pose of frame C in frame B  ->  pose of C in A."""
    r = _rotate(a[3:], b[:3])
    return (a[0] + r[0], a[1] + r[1], a[2] + r[2]) + _qmul(a[3:], b[3:])


def inverse(a):
    """pose of B in A  ->  pose of A in B."""
    qi = (-a[3], -a[4], -a[5], a[6])
    r = _rotate(qi, a[:3])
    return (-r[0], -r[1], -r[2]) + qi


def yaw_of_quat(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def clean_frame(name):
    """Frame names are compared without a leading slash (old drivers still send '/laser')."""
    return str(name).lstrip('/')


def checked(tf7):
    """The 7 numbers as floats with a unit quaternion, or None when they cannot be a transform
    (not finite, or a quaternion that is not close to length 1: tf2 refuses those too)."""
    try:
        v = tuple(float(c) for c in tf7)
    except (TypeError, ValueError):
        return None
    if len(v) != 7 or not all(math.isfinite(c) for c in v):
        return None
    n2 = v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6]
    if abs(n2 - 1.0) > QUAT_NORM_TOL:
        return None
    n = math.sqrt(n2)
    return v[:3] + (v[3] / n, v[4] / n, v[5] / n, v[6] / n)


class Found(object):
    """Result of a lookup: pose of `source` in `target`."""
    __slots__ = ('target', 'source', 'translation', 'rotation', 'stamp')

    def __init__(self, target, source, tf7, stamp):
        self.target, self.source = target, source
        self.translation = tf7[:3]      # (x, y, z)
        self.rotation = tf7[3:]         # (x, y, z, w)
        self.stamp = stamp              # oldest stamp of the moving links used; None = all static

    @property
    def yaw(self):
        return yaw_of_quat(self.rotation)

    def matrix(self):
        """Rotation as three rows (a plain 3 x 3 list)."""
        x, y, z, w = self.rotation
        return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


class TransformTree(object):
    """Latest transform of every frame to its parent. Thread safe. No ROS in here."""

    def __init__(self):
        self._lock = threading.Lock()
        self._links = {}        # child -> (parent, tf7 pose of child in parent, stamp or None)
        self.rejected = 0

    def set(self, parent, child, tf7, stamp=None, static=False):
        """Store one link; the newest received one wins. False when it was refused."""
        parent, child = clean_frame(parent), clean_frame(child)
        v = checked(tf7)
        if v is None or not parent or not child or parent == child:
            self.rejected += 1
            return False
        with self._lock:
            self._links[child] = (parent, v, None if static else stamp)
        return True

    def frames(self):
        with self._lock:
            fs = set(self._links)
            fs.update(p for p, _v, _s in self._links.values())
        return sorted(fs)

    def _chain(self, frame):
        """[(ancestor, pose of `frame` in that ancestor, oldest stamp so far)], nearest first,
        starting with the frame itself. Call with the lock held."""
        out, seen, tf7, stamp, cur = [(frame, IDENTITY, None)], set([frame]), IDENTITY, None, frame
        while cur in self._links and len(out) <= MAX_DEPTH:
            parent, link, s = self._links[cur]
            if parent in seen:          # a loop in the published tree: stop, do not spin
                break
            tf7 = compose(link, tf7)
            if s is not None:
                stamp = s if stamp is None else min(stamp, s)
            out.append((parent, tf7, stamp))
            seen.add(parent)
            cur = parent
        return out

    def lookup(self, target, source):
        """Latest pose of `source` in `target` (a Found), or TransformError."""
        target, source = clean_frame(target), clean_frame(source)
        if target == source:
            return Found(target, source, IDENTITY, None)
        with self._lock:
            known = set(self._links)
            for parent, _v, _s in self._links.values():
                known.add(parent)
            for f in (target, source):
                if f not in known:
                    raise TransformError('frame "%s" is not in TF (known: %s)'
                                         % (f, ', '.join(sorted(known)) or 'none yet'))
            up_src = self._chain(source)
            up_tgt = self._chain(target)
        in_src = dict((anc, (tf7, stamp)) for anc, tf7, stamp in up_src)
        for anc, tgt_in_anc, s_t in up_tgt:              # nearest shared ancestor first
            if anc in in_src:
                src_in_anc, s_s = in_src[anc]
                stamps = [s for s in (s_t, s_s) if s is not None]
                return Found(target, source, compose(inverse(tgt_in_anc), src_in_anc),
                             min(stamps) if stamps else None)
        raise TransformError('frames "%s" and "%s" are not connected in TF' % (target, source))


# ---------------------------------------------------------------------------- ROS layer
def _tf7_of(msg):
    """geometry_msgs/TransformStamped -> the 7 numbers."""
    t, q = msg.transform.translation, msg.transform.rotation
    return (t.x, t.y, t.z, q.x, q.y, q.z, q.w)


class TransformBroadcaster(object):
    """Sends transforms on /tf, exactly as tf2_ros.TransformBroadcaster does (that class is
    plain Python too: one publisher of tf2_msgs/TFMessage)."""

    def __init__(self, queue_size=100):
        import rospy
        from tf2_msgs.msg import TFMessage
        self._msg = TFMessage
        self._pub = rospy.Publisher('/tf', TFMessage, queue_size=queue_size)

    def sendTransform(self, transform):
        if not isinstance(transform, (list, tuple)):
            transform = [transform]
        self._pub.publish(self._msg(list(transform)))


class TransformReader(object):
    """Listens to /tf and /tf_static and answers "latest transform between two frames".

    subscribe=False builds it without any ROS connection: feed() can then be called by hand
    (used by the unit tests)."""

    def __init__(self, subscribe=True):
        self.tree = TransformTree()
        self.received = 0
        if subscribe:
            import rospy
            from tf2_msgs.msg import TFMessage
            # /tf_static is latched: every static transform arrives once, on connection.
            self._subs = [
                rospy.Subscriber('/tf', TFMessage, self.feed, queue_size=None, buff_size=65536),
                rospy.Subscriber('/tf_static', TFMessage, self._feed_static, queue_size=None,
                                 buff_size=65536)]

    def _feed_static(self, msg):
        self.feed(msg, static=True)

    def feed(self, msg, static=False):
        """One tf2_msgs/TFMessage."""
        for t in msg.transforms:
            self.received += 1
            self.tree.set(t.header.frame_id, t.child_frame_id, _tf7_of(t),
                          stamp=t.header.stamp.to_sec(), static=static)

    def lookup(self, target, source, timeout=0.0):
        """Latest pose of `source` in `target` (a Found). Waits up to `timeout` seconds (wall
        clock) for the transform to appear, then raises TransformError."""
        deadline = time.time() + max(0.0, float(timeout))
        while True:
            try:
                return self.tree.lookup(target, source)
            except TransformError:
                if time.time() >= deadline or self._shutdown():
                    raise
            time.sleep(0.01)

    @staticmethod
    def _shutdown():
        try:
            import rospy
            return rospy.is_shutdown()
        except Exception:        # no ROS in this interpreter (unit tests without ROS)
            return False
