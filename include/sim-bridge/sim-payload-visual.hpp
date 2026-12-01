#ifndef SIM_PAYLOAD_VISUAL_HPP_
#define SIM_PAYLOAD_VISUAL_HPP_

#include <cmath>
#include <memory>
#include <vector>

#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChPhysicsItem.h"

namespace _acsl_ {
namespace _bridge_ {

// A visualization-only sphere: no mass, collision model, or solver coordinates.
// World-space mesh vertices let both Irrlicht and VSG update its position and
// visibility without rebinding their cached primitive shapes during flight.
class PayloadVisual : public chrono::ChPhysicsItem {
public:
    explicit PayloadVisual(std::shared_ptr<chrono::ChBody> chassis)
        : chassis_(chassis), mesh_(chrono_types::make_shared<chrono::ChTriangleMeshConnected>()) {
        SetName("experiment_payload_visual");
        constexpr int rings = 16;
        constexpr int slices = 32;
        for (int ring = 0; ring <= rings; ++ring) {
            const double theta = chrono::CH_PI * ring / rings;
            for (int slice = 0; slice <= slices; ++slice) {
                const double phi = 2.0 * chrono::CH_PI * slice / slices;
                directions_.emplace_back(std::sin(theta) * std::cos(phi),
                                         std::sin(theta) * std::sin(phi), std::cos(theta));
            }
        }
        mesh_->GetCoordsVertices().resize(directions_.size());
        mesh_->GetCoordsNormals() = directions_;
        auto& faces = mesh_->GetIndicesVertexes();
        for (int ring = 0; ring < rings; ++ring) {
            for (int slice = 0; slice < slices; ++slice) {
                const int a = ring * (slices + 1) + slice;
                const int b = a + slices + 1;
                if (ring > 0)
                    faces.emplace_back(a, b, a + 1);
                if (ring < rings - 1)
                    faces.emplace_back(a + 1, b, b + 1);
            }
        }
        mesh_->GetIndicesNormals() = faces;
        mesh_->GetIndicesMaterials().assign(faces.size(), 0);

        auto material = chrono_types::make_shared<chrono::ChVisualMaterial>();
        material->SetDiffuseColor(chrono::ChColor(0.70f, 0.73f, 0.78f));
        material->SetSpecularColor(chrono::ChColor(0.95f, 0.95f, 0.95f));
        material->SetSpecularExponent(80.0f);
        material->SetMetallic(0.8f);
        material->SetRoughness(0.25f);

        auto shape = chrono_types::make_shared<chrono::ChVisualShapeTriangleMesh>();
        shape->SetMesh(mesh_, false);
        shape->SetMutable(true);
        shape->AddMaterial(material);
        AddVisualShape(shape);
        UpdateMesh();
    }

    void SetPayload(double mass, double radius, const chrono::ChVector3d& offset) {
        radius_ = mass > 0.0 ? radius : 0.0;
        offset_ = offset;
        UpdateMesh();
    }

    void Update(double time, bool update_assets = true) override {
        // ChSystem updates bodies before other physics items, so the sphere
        // follows the chassis's latest pose before either renderer sees it.
        if (update_assets)
            UpdateMesh();
        chrono::ChPhysicsItem::Update(time, update_assets);
    }

private:
    void UpdateMesh() {
        const auto chassis = chassis_.lock();
        const auto center = chassis ? chassis->TransformPointLocalToParent(offset_) : chrono::VNULL;
        const double radius = chassis ? radius_ : 0.0;
        auto& vertices = mesh_->GetCoordsVertices();
        for (std::size_t i = 0; i < vertices.size(); ++i)
            vertices[i] = center + radius * directions_[i];
        // An inactive payload has zero-area faces and produces no pixels.
        // Keep topology and normals intact so pickup restores the same mesh.
    }

    std::weak_ptr<chrono::ChBody> chassis_;
    std::shared_ptr<chrono::ChTriangleMeshConnected> mesh_;
    std::vector<chrono::ChVector3d> directions_;
    chrono::ChVector3d offset_{0, 0, 0};
    double radius_{0.0};
};

}  // namespace _bridge_
}  // namespace _acsl_

#endif  // SIM_PAYLOAD_VISUAL_HPP_
