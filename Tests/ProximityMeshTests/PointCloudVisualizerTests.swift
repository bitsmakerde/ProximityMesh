import RealityKit
import Testing
@testable import ProximityMesh

/// The visualizer must fill one preallocated LowLevelMesh per style instead of regenerating meshes each tick.
@MainActor
struct PointCloudVisualizerTests {
    private let viewpoint = ProximityViewpoint(position: .zero, forward: SIMD3<Float>(0, 0, -1))

    @Test
    func updatesReuseOneLowLevelMeshResource() throws {
        let visualizer = PointCloudVisualizer(config: ProximityConfig(maxPointCount: 4))

        visualizer.update(points: [point(x: 0)], viewpoint: viewpoint)
        let entity = try #require(visualizer.rootEntity.children.first as? ModelEntity)
        let resource = try #require(entity.model?.mesh)
        let lowLevelMesh = try #require(resource.lowLevelMesh)

        visualizer.update(points: [point(x: 0), point(x: 1)], viewpoint: viewpoint)

        #expect(entity.model?.mesh === resource)
        #expect(lowLevelMesh.parts.map(\.indexCount) == [12])
    }

    @Test
    func clampsToMaxPointCountAndHidesWhenEmpty() throws {
        let visualizer = PointCloudVisualizer(config: ProximityConfig(maxPointCount: 2))

        visualizer.update(points: (0..<5).map { point(x: Float($0)) }, viewpoint: viewpoint)
        let entity = try #require(visualizer.rootEntity.children.first as? ModelEntity)
        let lowLevelMesh = try #require(entity.model?.mesh.lowLevelMesh)

        #expect(lowLevelMesh.parts.map(\.indexCount) == [12])
        #expect(entity.isEnabled)

        visualizer.update(points: [], viewpoint: viewpoint)

        #expect(!entity.isEnabled)
    }

    private func point(x: Float) -> ProximityPoint {
        ProximityPoint(position: SIMD3<Float>(x, 0, -1), radius: 0.01, style: .mid)
    }
}
