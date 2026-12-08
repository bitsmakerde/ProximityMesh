import RealityKit
import simd
import Testing
@testable import ProximityMesh

/// Pure billboard geometry used to fill the preallocated point-cloud mesh in place.
struct BillboardGeometryTests {
    private let axes = BillboardGeometry.axes(forward: SIMD3<Float>(0, 0, -1))

    @Test
    func singlePointProducesCameraFacingQuad() {
        let point = ProximityPoint(position: SIMD3<Float>(1, 2, 3), radius: 0.5, style: .mid)

        let (quads, vertices) = writeQuads([point], pointCapacity: 1)

        #expect(quads.pointCount == 1)
        #expect(quads.indexCount == 6)
        expectPositions(vertices, [
            SIMD3<Float>(1, 2.5, 3),
            SIMD3<Float>(1.5, 2, 3),
            SIMD3<Float>(1, 1.5, 3),
            SIMD3<Float>(0.5, 2, 3)
        ])
        #expect(vertices.allSatisfy { isClose($0.normal, SIMD3<Float>(0, 0, 1)) })
        expectBounds(quads.bounds, min: SIMD3<Float>(0.5, 1.5, 3), max: SIMD3<Float>(1.5, 2.5, 3))
    }

    @Test
    func secondPointFillsFollowingVertexSlots() {
        let points = [
            ProximityPoint(position: .zero, radius: 1, style: .near),
            ProximityPoint(position: SIMD3<Float>(4, 0, 0), radius: 0.5, style: .near)
        ]

        let (quads, vertices) = writeQuads(points, pointCapacity: 2)

        #expect(quads.pointCount == 2)
        #expect(quads.indexCount == 12)
        expectPositions(Array(vertices[4...]), [
            SIMD3<Float>(4, 0.5, 0),
            SIMD3<Float>(4.5, 0, 0),
            SIMD3<Float>(4, -0.5, 0),
            SIMD3<Float>(3.5, 0, 0)
        ])
        expectBounds(quads.bounds, min: SIMD3<Float>(-1, -1, 0), max: SIMD3<Float>(4.5, 1, 0))
    }

    @Test
    func indexPatternRepeatsQuadTemplatePerPoint() {
        #expect(BillboardGeometry.indices(pointCapacity: 2) == [0, 2, 1, 0, 3, 2, 4, 6, 5, 4, 7, 6])
    }

    @Test
    func clampsToVertexCapacity() {
        let points = (0..<3).map {
            ProximityPoint(position: SIMD3<Float>(Float($0), 0, 0), radius: 0.25, style: .far)
        }

        let (quads, _) = writeQuads(points, pointCapacity: 2)

        #expect(quads.pointCount == 2)
        #expect(quads.indexCount == 12)
        expectBounds(quads.bounds, min: SIMD3<Float>(-0.25, -0.25, 0), max: SIMD3<Float>(1.25, 0.25, 0))
    }

    @Test
    func emptyInputWritesNothing() {
        let (quads, vertices) = writeQuads([], pointCapacity: 1)

        #expect(quads.pointCount == 0)
        #expect(quads.indexCount == 0)
        #expect(quads.bounds == .empty)
        #expect(vertices.allSatisfy { $0.position == .zero && $0.normal == .zero })
    }

    // MARK: - Helpers

    private func writeQuads(
        _ points: [ProximityPoint],
        pointCapacity: Int
    ) -> (BillboardQuads, [BillboardVertex]) {
        var vertices = [BillboardVertex](
            repeating: BillboardVertex(position: .zero, normal: .zero),
            count: pointCapacity * BillboardGeometry.verticesPerPoint
        )
        let quads = vertices.withUnsafeMutableBufferPointer {
            BillboardGeometry.writeQuads(for: points, axes: axes, into: $0)
        }
        return (quads, vertices)
    }

    private func isClose(_ lhs: SIMD3<Float>, _ rhs: SIMD3<Float>) -> Bool {
        simd_distance(lhs, rhs) < 1e-5
    }

    private func expectPositions(
        _ vertices: [BillboardVertex],
        _ expected: [SIMD3<Float>],
        sourceLocation: SourceLocation = #_sourceLocation
    ) {
        let positions = Array(vertices.prefix(expected.count).map(\.position))
        #expect(positions.count == expected.count, sourceLocation: sourceLocation)
        #expect(
            zip(positions, expected).allSatisfy { isClose($0, $1) },
            "\(positions) != \(expected)",
            sourceLocation: sourceLocation
        )
    }

    private func expectBounds(
        _ bounds: BoundingBox,
        min: SIMD3<Float>,
        max: SIMD3<Float>,
        sourceLocation: SourceLocation = #_sourceLocation
    ) {
        #expect(
            isClose(bounds.min, min) && isClose(bounds.max, max),
            "\(bounds) != [\(min), \(max)]",
            sourceLocation: sourceLocation
        )
    }
}
