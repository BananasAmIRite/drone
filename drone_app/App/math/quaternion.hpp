#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>



class Quaternion {
    private:
        Eigen::Vector4f qvec; 
    public: 
        Quaternion(Eigen::Vector4f quat) : qvec(quat) {}
        Quaternion(float w, float x, float y, float z) : qvec(w, x, y, z) {}

        // H is a matrix that can convert a vector into a pure vector quaternion matrix
        static Eigen::Matrix<float, 4, 3> H() {
            Eigen::Matrix<float, 4, 3> h;
            h << Eigen::RowVector3f::Zero(),
                 Eigen::Matrix3f::Identity();
            return h;
        }

        void normalize() {
            qvec.normalize(); 
        }

        // T is the conjugate matrix: T() * q = (w, -x, -y, -z)
        static Eigen::Matrix4f T() {
            return Eigen::Vector4f(1, -1, -1, -1).asDiagonal();
        }

        // The quaternion as a column (w, x, y, z)
        const Eigen::Vector4f& vec() const { return qvec; }

        Eigen::Matrix3f hat() const {
            float wx = qvec[1]; 
            float wy = qvec[2]; 
            float wz = qvec[3];   
            Eigen::Matrix3f ha;
            ha << 0, -wz, wy, 
                  wz, 0, -wx, 
                  -wy, wx, 0; 
            return ha; 
        }

        Eigen::Matrix4f L() const {
            float s = qvec[0]; 
            Eigen::Vector3f v = qvec.tail(3); 

            Eigen::Matrix4f l; 
            l << s,       -v.transpose(), 
                 v, s * Eigen::Matrix3f::Identity() + hat(); 
            return l; 
        }

        Eigen::Matrix4f R() const {
            float s = qvec[0]; 
            Eigen::Vector3f v = qvec.tail(3); 

            Eigen::Matrix4f l; 
            l << s,       -v.transpose(), 
                 v, s * Eigen::Matrix3f::Identity() - hat(); 
            return l; 
        }

        Eigen::Matrix3f Q() const {
            return H().transpose() * L() * R().transpose() * H(); 
        }

        // (roll, pitch, yaw) in radians, for a unit quaternion and axes x up, y forward, z left:
        //   roll:  about y, right side down = +, -pi to pi
        //   pitch: about z, nose down = +, -pi/2 to pi/2
        //   yaw:   about x, turned left = +, -pi to pi
        // Applied as yaw, then pitch, then roll. Roll and yaw are not reliable near pitch = +-90 degrees.
        Eigen::Vector3f rpy() const {
            const Eigen::Vector3f ypr = Q().canonicalEulerAngles(0, 2, 1);
            return Eigen::Vector3f(ypr[2], ypr[1], ypr[0]);
        }

        // this * other
        Quaternion operator*(const Quaternion& other) const {
            return Quaternion(L() * other.qvec); 
        }
};

// (k x 4 matrix) * quaternion = k-vector
template <typename Derived>
Eigen::Matrix<float, Derived::RowsAtCompileTime, 1> operator*(const Eigen::MatrixBase<Derived>& matrix, const Quaternion& q) {
    return matrix * q.vec();
}
