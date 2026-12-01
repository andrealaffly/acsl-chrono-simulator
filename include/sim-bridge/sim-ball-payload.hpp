#ifndef SIM_BALL_PAYLOAD_HPP_
#define SIM_BALL_PAYLOAD_HPP_

#include <array>
#include <memory>
#include <string>

#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"

namespace _acsl_ {
namespace _bridge_ {

// Port the original tailsitter's box and two free balls to QUADM. The mounting
// frame is relative to the chassis (body/NED axes), not the tailsitter's CAD pose.
inline void AddQuadmTwoBallPayload(chrono::ChSystemNSC& system,
                                  const std::shared_ptr<chrono::ChBodyAuxRef>& chassis) {
    const std::string box_asset = "../chrono-assets/models/tailsitter/tailsitter_shapes/box.obj";
    // The box extends 5 cm downward from its open top. Its floor sits just above
    // QUADM's upper chassis surface; both balls are visible from the chase camera.
    // QUADM sets its COM pose directly during construction. The cached REF pose
    // is only refreshed by the first system update, which has not happened yet.
    const auto chassis_frame = chassis->GetFrameCOMToAbs() * chassis->GetFrameRefToCOM();
    const auto box_frame = chassis_frame * chrono::ChFramed(chrono::ChVector3d(0, 0, -0.125));

    auto box = chrono_types::make_shared<chrono::ChBodyAuxRef>();
    box->SetName("quadm_payload_box");
    box->SetMass(0.142211570470112);
    box->SetInertiaXX(chrono::ChVector3d(0.000475676703258402, 0.000431812269027828,
                                      0.000781017171981662));
    box->SetFrameCOMToRef(chrono::ChFramed(chrono::ChVector3d(0, 0, 0.025)));
    box->SetFrameRefToAbs(box_frame);

    auto box_shape = chrono_types::make_shared<chrono::ChVisualShapeModelFile>();
    box_shape->SetFilename(box_asset);
    box_shape->SetColor(chrono::ChColor(0.15f, 0.25f, 0.30f));
    box_shape->SetOpacity(0.2f);
    box->AddVisualShape(box_shape);

    auto box_material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    box_material->SetRollingFriction(0.01f);
    box_material->SetSpinningFriction(0.01f);
    auto mesh = chrono::ChTriangleMeshConnected::CreateFromWavefrontFile(box_asset, false, true);
    mesh->RepairDuplicateVertexes(1e-9);
    box->AddCollisionShape(chrono_types::make_shared<chrono::ChCollisionShapeTriangleMesh>(
        box_material, mesh, false, false, 0.005));
    box->EnableCollision(true);
    // The tray is rigidly mounted to the chassis. Their collision envelopes
    // overlap at the mount, so exclude that pair instead of fighting the weld.
    // Balls and ground retain their default masks and still collide with it.
    box->GetCollisionModel()->SetFamily(1);
    if (chassis->GetCollisionModel())
        chassis->GetCollisionModel()->DisallowCollisionsWith(1);
    system.AddBody(box);

    auto mount = chrono_types::make_shared<chrono::ChLinkMateFix>();
    mount->SetName("quadm_payload_mount");
    mount->Initialize(chassis, box);
    system.AddLink(mount);

    auto ball_material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    ball_material->SetFriction(1.0f);
    ball_material->SetDampingF(0.5f);
    const std::array<chrono::ChVector3d, 2> positions = {
        chrono::ChVector3d(-0.024, -0.020, 0.020),
        chrono::ChVector3d( 0.024,  0.020, 0.020)
    };
    const std::array<std::string, 2> textures = {"textures/bluewhite.png", "textures/redwhite.png"};
    for (std::size_t i = 0; i < positions.size(); ++i) {
        // Same 15 mm radius and approximately 0.30 kg mass as each original ball.
        auto ball = chrono_types::make_shared<chrono::ChBodyEasySphere>(
            0.015, 1.5 * 14147.1, ball_material);
        ball->SetName("quadm_payload_ball_" + std::to_string(i + 1));
        ball->SetPos(box_frame.TransformPointLocalToParent(positions[i]));
        ball->SetRot(box_frame.GetRot());
        ball->GetVisualShape(0)->SetTexture(chrono::GetChronoDataFile(textures[i]));
        system.AddBody(ball);
    }
}

}  // namespace _bridge_
}  // namespace _acsl_

#endif  // SIM_BALL_PAYLOAD_HPP_
