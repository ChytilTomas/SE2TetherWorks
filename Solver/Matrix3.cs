using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>3 x 3 matrix in doubles, for column vectors.</summary>
internal struct Matrix3
{
    public double Xx, Xy, Xz, Yx, Yy, Yz, Zx, Zy, Zz;

    public static Matrix3 Diagonal(double s) => new() { Xx = s, Yy = s, Zz = s };
    /// <summary>s times n nT.</summary>
    public static Matrix3 Along(in Vector3D n, double s)
    {
        double x = s * n.X, y = s * n.Y, z = s * n.Z;
        return new() { Xx = x * n.X, Xy = x * n.Y, Xz = x * n.Z, Yx = y * n.X, Yy = y * n.Y, Yz = y * n.Z, Zx = z * n.X, Zy = z * n.Y, Zz = z * n.Z };
    }
    public static Matrix3 Columns(in Vector3D a, in Vector3D b, in Vector3D c) => new() { Xx = a.X, Yx = a.Y, Zx = a.Z, Xy = b.X, Yy = b.Y, Zy = b.Z, Xz = c.X, Yz = c.Y, Zz = c.Z };

    public static Matrix3 operator +(in Matrix3 a, in Matrix3 b) => new()
    {
        Xx = a.Xx + b.Xx, Xy = a.Xy + b.Xy, Xz = a.Xz + b.Xz, Yx = a.Yx + b.Yx, Yy = a.Yy + b.Yy, Yz = a.Yz + b.Yz, Zx = a.Zx + b.Zx, Zy = a.Zy + b.Zy, Zz = a.Zz + b.Zz,
    };
    public static Matrix3 operator -(in Matrix3 a, in Matrix3 b) => new()
    {
        Xx = a.Xx - b.Xx, Xy = a.Xy - b.Xy, Xz = a.Xz - b.Xz, Yx = a.Yx - b.Yx, Yy = a.Yy - b.Yy, Yz = a.Yz - b.Yz, Zx = a.Zx - b.Zx, Zy = a.Zy - b.Zy, Zz = a.Zz - b.Zz,
    };
    public static Vector3D operator *(in Matrix3 m, in Vector3D v) => new(m.Xx * v.X + m.Xy * v.Y + m.Xz * v.Z, m.Yx * v.X + m.Yy * v.Y + m.Yz * v.Z, m.Zx * v.X + m.Zy * v.Y + m.Zz * v.Z);
    public static Matrix3 operator *(in Matrix3 a, in Matrix3 b) => new()
    {
        Xx = a.Xx * b.Xx + a.Xy * b.Yx + a.Xz * b.Zx, Xy = a.Xx * b.Xy + a.Xy * b.Yy + a.Xz * b.Zy, Xz = a.Xx * b.Xz + a.Xy * b.Yz + a.Xz * b.Zz,
        Yx = a.Yx * b.Xx + a.Yy * b.Yx + a.Yz * b.Zx, Yy = a.Yx * b.Xy + a.Yy * b.Yy + a.Yz * b.Zy, Yz = a.Yx * b.Xz + a.Yy * b.Yz + a.Yz * b.Zz,
        Zx = a.Zx * b.Xx + a.Zy * b.Yx + a.Zz * b.Zx, Zy = a.Zx * b.Xy + a.Zy * b.Yy + a.Zz * b.Zy, Zz = a.Zx * b.Xz + a.Zy * b.Yz + a.Zz * b.Zz,
    };
    /// <summary>The matrix that does v x ...</summary>
    public static Matrix3 Cross(in Vector3D v, double s) => new() { Xy = -v.Z * s, Xz = v.Y * s, Yx = v.Z * s, Yz = -v.X * s, Zx = -v.Y * s, Zy = v.X * s };
    /// <summary>a turned, times b: what the elimination needs most, without making the turned one.</summary>
    public static Matrix3 TurnedTimes(in Matrix3 a, in Matrix3 b) => new()
    {
        Xx = a.Xx * b.Xx + a.Yx * b.Yx + a.Zx * b.Zx, Xy = a.Xx * b.Xy + a.Yx * b.Yy + a.Zx * b.Zy, Xz = a.Xx * b.Xz + a.Yx * b.Yz + a.Zx * b.Zz,
        Yx = a.Xy * b.Xx + a.Yy * b.Yx + a.Zy * b.Zx, Yy = a.Xy * b.Xy + a.Yy * b.Yy + a.Zy * b.Zy, Yz = a.Xy * b.Xz + a.Yy * b.Yz + a.Zy * b.Zz,
        Zx = a.Xz * b.Xx + a.Yz * b.Yx + a.Zz * b.Zx, Zy = a.Xz * b.Xy + a.Yz * b.Yy + a.Zz * b.Zy, Zz = a.Xz * b.Xz + a.Yz * b.Yz + a.Zz * b.Zz,
    };
    /// <summary>m turned, times v.</summary>
    public static Vector3D TurnedTimes(in Matrix3 m, in Vector3D v) => new(m.Xx * v.X + m.Yx * v.Y + m.Zx * v.Z, m.Xy * v.X + m.Yy * v.Y + m.Zy * v.Z, m.Xz * v.X + m.Yz * v.Y + m.Zz * v.Z);
    public static Matrix3 operator *(in Matrix3 a, double s) => new() { Xx = a.Xx * s, Xy = a.Xy * s, Xz = a.Xz * s, Yx = a.Yx * s, Yy = a.Yy * s, Yz = a.Yz * s, Zx = a.Zx * s, Zy = a.Zy * s, Zz = a.Zz * s };
    public readonly double Trace => Xx + Yy + Zz;
    public readonly Matrix3 Turned => new() { Xx = Xx, Xy = Yx, Xz = Zx, Yx = Xy, Yy = Yy, Yz = Zy, Zx = Xz, Zy = Yz, Zz = Zz };
    public readonly Matrix3 Inverse()
    {
        double a = Yy * Zz - Yz * Zy, b = Yz * Zx - Yx * Zz, c = Yx * Zy - Yy * Zx, s = 1 / (Xx * a + Xy * b + Xz * c);
        return new()
        {
            Xx = a * s, Xy = (Xz * Zy - Xy * Zz) * s, Xz = (Xy * Yz - Xz * Yy) * s,
            Yx = b * s, Yy = (Xx * Zz - Xz * Zx) * s, Yz = (Xz * Yx - Xx * Yz) * s,
            Zx = c * s, Zy = (Xy * Zx - Xx * Zy) * s, Zz = (Xx * Yy - Xy * Yx) * s,
        };
    }
}
