import math

"""ROS-freie Quaternion- und Eulerwinkeloperationen fuer die Sensorfusion.

Das Modul stellt die kleinen geometrischen Grundoperationen bereit, die fuer
die Orientierung und Projektion der 2D-LiDAR-Messwerte benoetigt werden.
Quaternionen werden durchgehend als Tupel ``(x, y, z, w)`` dargestellt, genau
wie in ROS-Quaternion-Nachrichten. Winkel werden bei den oeffentlichen
Funktionen in Radiant uebergeben beziehungsweise von den Formeln in Radiant
verwendet.
"""


def quaternion_multiply(a, b):
    """Multipliziert zwei Quaternionen in der Reihenfolge ``a * b``.

    Die Komponenten werden als ``(x, y, z, w)`` interpretiert. Mit dieser
    Hamilton-Multiplikation lassen sich Drehungen zusammenfassen; die
    Funktion normalisiert die Quaternionen nicht.

    Args:
        a: Erster Quaternion als Tupel ``(x, y, z, w)``.
        b: Zweiter Quaternion als Tupel ``(x, y, z, w)``.

    Returns:
        Das Produkt ``a * b`` als Tupel ``(x, y, z, w)``.
    """
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz
    )


def rotate_vector(v, q):
    """Dreht einen 3D-Vektor mit einem Quaternion.

    Die Formel bildet ``v' = q * (v, 0) * inverse(q)``. Damit kann ein Punkt
    aus der lokalen LiDAR-Lage in die durch ``q`` beschriebene Orientierung
    ueberfuehrt werden. Das Quaternion sollte als normalisierte Rotation
    uebergeben werden.

    Args:
        v: Zu rotierender Vektor ``(x, y, z)``.
        q: Rotation als Quaternion ``(x, y, z, w)``.

    Returns:
        Der gedrehte Vektor als Tupel ``(x, y, z)``.
    """
    qx, qy, qz, qw = q
    q_conj = (-qx, -qy, -qz, qw)
    v_quat = (v[0], v[1], v[2], 0.0)
    res = quaternion_multiply(quaternion_multiply(q, v_quat), q_conj)
    return (res[0], res[1], res[2])


def euler_to_quaternion(roll, pitch, yaw):
    """Wandelt Euler-Winkel in einen ROS-kompatiblen Quaternion um.

    Die Reihenfolge entspricht einer Roll-Pitch-Yaw-Drehung mit den Achsen
    X/Y/Z. Alle drei Eingabewinkel muessen in Radiant angegeben werden.

    Args:
        roll: Drehung um die X-Achse in Radiant.
        pitch: Drehung um die Y-Achse in Radiant.
        yaw: Drehung um die Z-Achse in Radiant.

    Returns:
        Die Rotation als Tupel ``(x, y, z, w)``.
    """
    cy = math.cos(yaw/2)
    sy = math.sin(yaw/2)
    cp = math.cos(pitch/2)
    sp = math.sin(pitch/2)
    cr = math.cos(roll/2)
    sr = math.sin(roll/2)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw
