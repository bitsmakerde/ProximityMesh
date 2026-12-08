import RealityKit
import CoreGraphics
import Metal
import simd

/// Renders nearby mesh samples as camera-facing 2D markers.
/// Bakes each distance band into one mesh to keep draw calls low.
/// Each mesh is a `LowLevelMesh` allocated once for `maxPointCount` points and refilled in place per update.
@MainActor
public final class PointCloudVisualizer {
    public let rootEntity = Entity()

    private struct StyleMesh {
        let entity: ModelEntity
        let mesh: LowLevelMesh
    }

    private let config: ProximityConfig
    private let materials: [ProximityPointStyle: UnlitMaterial]
    private var styleMeshes: [ProximityPointStyle: StyleMesh] = [:]

    public init(config: ProximityConfig) {
        self.config = config
        self.materials = Self.makeMaterials(config: config)
    }

    /// Updates the point cloud to display at the given world-space positions.
    public func update(positions: [SIMD3<Float>]) {
        let points = positions.map {
            ProximityPoint(position: $0, radius: config.pointRadius, style: .mid)
        }
        update(
            points: points,
            viewpoint: ProximityViewpoint(position: .zero, forward: SIMD3<Float>(0, 0, -1))
        )
    }

    /// Updates the point cloud using a default forward-facing billboard orientation.
    public func update(points: [ProximityPoint]) {
        update(
            points: points,
            viewpoint: ProximityViewpoint(position: .zero, forward: SIMD3<Float>(0, 0, -1))
        )
    }

    /// Updates the point cloud to display at the given world-space positions.
    public func update(points: [ProximityPoint], viewpoint: ProximityViewpoint) {
        guard !points.isEmpty else {
            for styleMesh in styleMeshes.values {
                styleMesh.entity.isEnabled = false
            }
            return
        }

        let groupedPoints = Dictionary(grouping: points.prefix(config.maxPointCount), by: \.style)
        for style in ProximityPointStyle.allCases {
            update(style: style, points: groupedPoints[style] ?? [], viewpoint: viewpoint)
        }
    }

    /// Removes all points and clears the mesh.
    public func clear() {
        for styleMesh in styleMeshes.values {
            styleMesh.entity.removeFromParent()
        }
        styleMeshes.removeAll()
    }

    private static func makeMaterials(config: ProximityConfig) -> [ProximityPointStyle: UnlitMaterial] {
        func material(red: Float, green: Float, blue: Float, alpha: Float) -> UnlitMaterial {
            var mat = UnlitMaterial()
            mat.color = .init(
                tint: .init(
                    red: CGFloat(red),
                    green: CGFloat(green),
                    blue: CGFloat(blue),
                    alpha: CGFloat(alpha)
                )
            )
            if alpha < 1.0 {
                mat.blending = .transparent(opacity: .init(floatLiteral: alpha))
            }
            mat.readsDepth = !config.renderMarkersThroughVirtualGeometry
            mat.writesDepth = false
            return mat
        }

        return [
            .far: material(red: 0.10, green: 0.38, blue: 1.00, alpha: Swift.min(config.pointOpacity, 0.42)),
            .mid: material(red: 0.00, green: 0.88, blue: 1.00, alpha: Swift.min(config.pointOpacity, 0.68)),
            .near: material(red: 1.00, green: 0.48, blue: 0.08, alpha: Swift.min(config.pointOpacity, 0.86)),
            .danger: material(red: 1.00, green: 0.04, blue: 0.03, alpha: config.pointOpacity)
        ]
    }

    private func update(style: ProximityPointStyle, points: [ProximityPoint], viewpoint: ProximityViewpoint) {
        guard !points.isEmpty else {
            styleMeshes[style]?.entity.isEnabled = false
            return
        }

        do {
            if let existing = styleMeshes[style] {
                Self.fill(existing.mesh, with: points, viewpoint: viewpoint)
                existing.entity.isEnabled = true
            } else {
                let mesh = try Self.makeBillboardMesh(pointCapacity: config.maxPointCount)
                Self.fill(mesh, with: points, viewpoint: viewpoint)
                let resource = try MeshResource(from: mesh)
                let entity = ModelEntity(mesh: resource, materials: [materials[style] ?? UnlitMaterial()])
                configureOverlayRendering(for: entity)
                rootEntity.addChild(entity)
                styleMeshes[style] = StyleMesh(entity: entity, mesh: mesh)
            }
        } catch {
            print("PointCloudVisualizer: Failed to build billboard mesh: \(error)")
        }
    }

    private static func makeBillboardMesh(pointCapacity: Int) throws -> LowLevelMesh {
        var descriptor = LowLevelMesh.Descriptor()
        descriptor.vertexAttributes = [
            .init(semantic: .position, format: .float3, offset: MemoryLayout<BillboardVertex>.offset(of: \.position)!),
            .init(semantic: .normal, format: .float3, offset: MemoryLayout<BillboardVertex>.offset(of: \.normal)!)
        ]
        descriptor.vertexLayouts = [.init(bufferIndex: 0, bufferStride: MemoryLayout<BillboardVertex>.stride)]
        descriptor.vertexCapacity = pointCapacity * BillboardGeometry.verticesPerPoint
        descriptor.indexCapacity = pointCapacity * BillboardGeometry.indicesPerPoint
        descriptor.indexType = .uint32

        let mesh = try LowLevelMesh(descriptor: descriptor)
        let indices = BillboardGeometry.indices(pointCapacity: pointCapacity)
        mesh.withUnsafeMutableIndices { rawIndices in
            indices.withUnsafeBytes { rawIndices.copyMemory(from: $0) }
        }
        return mesh
    }

    /// Rewrites only the vertex buffer; the quad index pattern stays fixed.
    private static func fill(_ mesh: LowLevelMesh, with points: [ProximityPoint], viewpoint: ProximityViewpoint) {
        let axes = BillboardGeometry.axes(forward: viewpoint.forward)
        let vertexCapacity = mesh.vertexCapacity
        var quads = BillboardQuads(pointCount: 0, bounds: .empty)

        // Every vertex referenced by the part below is rewritten, so the previous contents are not needed.
        mesh.replaceUnsafeMutableBytes(bufferIndex: 0) { rawVertices in
            let vertices = rawVertices.bindMemory(to: BillboardVertex.self)
            quads = BillboardGeometry.writeQuads(
                for: points,
                axes: axes,
                into: UnsafeMutableBufferPointer(rebasing: vertices.prefix(vertexCapacity))
            )
        }

        mesh.parts.replaceAll([
            LowLevelMesh.Part(indexCount: quads.indexCount, topology: .triangle, bounds: quads.bounds)
        ])
    }

    private func configureOverlayRendering(for entity: ModelEntity) {
        guard config.renderMarkersThroughVirtualGeometry else { return }

        let sortGroup = ModelSortGroup(depthPass: .postPass)
        entity.components.set(ModelSortGroupComponent(group: sortGroup, order: 10_000))
    }
}
