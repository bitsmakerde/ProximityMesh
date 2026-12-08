import RealityKit
import simd

/// Vertex layout of the billboard point-cloud mesh.
struct BillboardVertex: Equatable {
    var position: SIMD3<Float>
    var normal: SIMD3<Float>
}

/// Camera-facing basis used to span each billboard quad.
struct BillboardAxes: Equatable {
    var right: SIMD3<Float>
    var up: SIMD3<Float>
    var normal: SIMD3<Float>
}

/// Result of writing billboard quads into a vertex buffer.
struct BillboardQuads: Equatable {
    var pointCount: Int
    var bounds: BoundingBox

    var indexCount: Int {
        pointCount * BillboardGeometry.indicesPerPoint
    }
}

/// Pure geometry for camera-facing point markers: one quad (4 vertices, 6 indices) per point.
enum BillboardGeometry {
    static let verticesPerPoint = 4
    static let indicesPerPoint = 6
    private static let templateIndices: [UInt32] = [0, 2, 1, 0, 3, 2]

    static func axes(forward rawForward: SIMD3<Float>) -> BillboardAxes {
        let fallbackForward = SIMD3<Float>(0, 0, -1)
        let forward = if simd_length_squared(rawForward) > 0.0001 {
            simd_normalize(rawForward)
        } else {
            fallbackForward
        }

        let worldUp = SIMD3<Float>(0, 1, 0)
        var right = simd_cross(forward, worldUp)
        if simd_length_squared(right) < 0.0001 {
            right = SIMD3<Float>(1, 0, 0)
        } else {
            right = simd_normalize(right)
        }

        let up = simd_normalize(simd_cross(right, forward))
        return BillboardAxes(right: right, up: up, normal: -forward)
    }

    /// Fixed quad index pattern for `pointCapacity` points; written once per mesh.
    static func indices(pointCapacity: Int) -> [UInt32] {
        var indices: [UInt32] = []
        indices.reserveCapacity(pointCapacity * indicesPerPoint)
        for point in 0..<pointCapacity {
            let baseVertex = UInt32(point * verticesPerPoint)
            for index in templateIndices {
                indices.append(index + baseVertex)
            }
        }
        return indices
    }

    /// Writes one quad per point into `vertices`, clamped to the buffer's point capacity.
    static func writeQuads(
        for points: [ProximityPoint],
        axes: BillboardAxes,
        into vertices: UnsafeMutableBufferPointer<BillboardVertex>
    ) -> BillboardQuads {
        let pointCount = Swift.min(points.count, vertices.count / verticesPerPoint)
        guard pointCount > 0 else {
            return BillboardQuads(pointCount: 0, bounds: .empty)
        }

        var minimum = SIMD3<Float>(repeating: .greatestFiniteMagnitude)
        var maximum = SIMD3<Float>(repeating: -.greatestFiniteMagnitude)

        for i in 0..<pointCount {
            let center = points[i].position
            let up = axes.up * points[i].radius
            let right = axes.right * points[i].radius
            let baseVertex = i * verticesPerPoint

            vertices[baseVertex] = BillboardVertex(position: center + up, normal: axes.normal)
            vertices[baseVertex + 1] = BillboardVertex(position: center + right, normal: axes.normal)
            vertices[baseVertex + 2] = BillboardVertex(position: center - up, normal: axes.normal)
            vertices[baseVertex + 3] = BillboardVertex(position: center - right, normal: axes.normal)

            let extent = simd_max(simd_abs(up), simd_abs(right))
            minimum = simd_min(minimum, center - extent)
            maximum = simd_max(maximum, center + extent)
        }

        return BillboardQuads(pointCount: pointCount, bounds: BoundingBox(min: minimum, max: maximum))
    }
}
