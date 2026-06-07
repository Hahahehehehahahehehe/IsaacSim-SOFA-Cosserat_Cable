#define SOFA_BRIDGE_BACKEND_BUILD

#include "sofa_bridge_backend.h"

#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/component/collision/geometry/SphereCollisionModel.h>
#include <sofa/component/statecontainer/MechanicalObject.h>
#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/helper/Utils.h>
#include <sofa/helper/system/FileRepository.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/common/init.h>
#include <sofa/simulation/graph/init.h>
#include <sofa/type/Vec.h>

#include <algorithm>
#include <cstdlib>
#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace
{
using TriangleIndices = std::array<int, 3>;

struct ContactProxy
{
    double x { 0.0 };
    double y { 0.0 };
    double z { 0.0 };
    double radius { 0.1 };
    double stiffness { 1000.0 };
};

struct ContactFeedback
{
    int active { 0 };
    int count { 0 };
    double forceNorm { 0.0 };
    double maxPenetration { 0.0 };
    double closestX { 0.0 };
    double closestY { 0.0 };
    double closestZ { 0.0 };
};

void quatToRotation9(const double qw, const double qx, const double qy, const double qz, double R[9])
{
    double w = qw;
    double x = qx;
    double y = qy;
    double z = qz;
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n > 1e-12)
    {
        w /= n;
        x /= n;
        y /= n;
        z /= n;
    }
    R[0] = 1.0 - 2.0 * (y * y + z * z);
    R[1] = 2.0 * (x * y - w * z);
    R[2] = 2.0 * (x * z + w * y);
    R[3] = 2.0 * (x * y + w * z);
    R[4] = 1.0 - 2.0 * (x * x + z * z);
    R[5] = 2.0 * (y * z - w * x);
    R[6] = 2.0 * (x * z - w * y);
    R[7] = 2.0 * (y * z + w * x);
    R[8] = 1.0 - 2.0 * (x * x + y * y);
}

void transformRestPoint(
    double lx,
    double ly,
    double lz,
    const double R[9],
    double tx,
    double ty,
    double tz,
    double& wx,
    double& wy,
    double& wz)
{
    wx = R[0] * lx + R[1] * ly + R[2] * lz + tx;
    wy = R[3] * lx + R[4] * ly + R[5] * lz + ty;
    wz = R[6] * lx + R[7] * ly + R[8] * lz + tz;
}

class SofaBridge
{
public:
    explicit SofaBridge(std::filesystem::path sofaPrefix)
        : m_sofaPrefix(std::move(sofaPrefix))
    {
        configureSofaPaths();
        sofa::simulation::common::init();
        sofa::simulation::graph::init();
        m_initialized = true;
    }

    ~SofaBridge()
    {
        unload();
        if (m_initialized)
        {
            sofa::simulation::graph::cleanup();
            sofa::simulation::common::cleanup();
        }
    }

    bool loadScene(const std::filesystem::path& scenePath)
    {
        unload();
        m_root = sofa::simulation::node::load(scenePath.string());
        if (!m_root)
        {
            m_lastError = "Failed to load scene: " + scenePath.string();
            return false;
        }

        sofa::simulation::node::initRoot(m_root.get());
        m_lastError.clear();
        return true;
    }

    bool step(int steps)
    {
        if (!m_root)
        {
            m_lastError = "No scene loaded.";
            return false;
        }

        for (int i = 0; i < steps; ++i)
        {
            sofa::simulation::node::animate(m_root.get(), m_root->getDt());
        }
        return true;
    }

    double time() const
    {
        return m_root ? static_cast<double>(m_root->getTime()) : 0.0;
    }

    bool setDt(double dt)
    {
        if (!m_root)
        {
            m_lastError = "No scene loaded.";
            return false;
        }
        if (dt <= 0.0)
        {
            m_lastError = "dt must be positive.";
            return false;
        }

        m_root->getContext()->setDt(dt);
        m_root->updateSimulationContext();
        m_lastError.clear();
        return true;
    }

    double dt() const
    {
        return m_root ? static_cast<double>(m_root->getDt()) : 0.0;
    }

    bool setGravity(double x, double y, double z)
    {
        if (!m_root)
        {
            m_lastError = "No scene loaded.";
            return false;
        }

        m_root->getContext()->setGravity(sofa::type::Vec3(x, y, z));
        m_root->updateSimulationContext();
        m_lastError.clear();
        return true;
    }

    bool gravity(double& x, double& y, double& z)
    {
        if (!m_root)
        {
            m_lastError = "No scene loaded.";
            return false;
        }

        const auto& value = m_root->getContext()->getGravity();
        x = value[0];
        y = value[1];
        z = value[2];
        m_lastError.clear();
        return true;
    }

    int mechanicalSize()
    {
        auto* state = mechanicalState();
        if (!state)
        {
            return 0;
        }
        return static_cast<int>(state->getSize());
    }

    bool mechanicalPosition(int index, double& x, double& y, double& z)
    {
        auto* state = mechanicalState();
        if (!state)
        {
            m_lastError = "Mechanical state not found.";
            return false;
        }

        const auto pointCount = state->getSize();
        if (index < 0 || static_cast<sofa::Size>(index) >= pointCount)
        {
            m_lastError = "Mechanical index out of range.";
            return false;
        }

        x = state->getPX(static_cast<sofa::Index>(index));
        y = state->getPY(static_cast<sofa::Index>(index));
        z = state->getPZ(static_cast<sofa::Index>(index));
        return true;
    }

    bool setMechanicalPosition(int index, double x, double y, double z)
    {
        auto* state = mechanicalState();
        if (!state)
        {
            m_lastError = "Mechanical state not found.";
            return false;
        }

        const auto pointCount = state->getSize();
        if (index < 0 || static_cast<sofa::Size>(index) >= pointCount)
        {
            m_lastError = "Mechanical index out of range.";
            return false;
        }

        auto* mechanicalObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>*>(state);
        if (mechanicalObject)
        {
            sofa::type::vector<double> position { x, y, z };
            mechanicalObject->forcePointPosition(static_cast<sofa::Index>(index), position);
            m_lastError.clear();
            return true;
        }

        auto* rigidObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3Types>*>(state);
        if (rigidObject)
        {
            auto* data = rigidObject->write(sofa::core::vec_id::write_access::position);
            auto& positions = *data->beginEdit();
            positions[static_cast<sofa::Index>(index)].getCenter() = sofa::type::Vec3(x, y, z);
            data->endEdit();
            m_lastError.clear();
            return true;
        }

        m_lastError = "Mechanical state is neither Vec3 nor Rigid3 MechanicalObject.";
        return false;
    }

    bool setMechanicalPose(int index, double x, double y, double z, double qw, double qx, double qy, double qz)
    {
        auto* state = mechanicalState();
        return setMechanicalPose(state, index, x, y, z, qw, qx, qy, qz);
    }

    bool setNamedMechanicalPose(
        const char* stateName,
        int index,
        double x,
        double y,
        double z,
        double qw,
        double qx,
        double qy,
        double qz)
    {
        auto* state = namedMechanicalState(stateName);
        if (!state)
        {
            m_lastError = std::string("Mechanical state not found: ") + (stateName ? stateName : "<null>");
            return false;
        }
        return setMechanicalPose(state, index, x, y, z, qw, qx, qy, qz);
    }

    bool setMechanicalPose(
        sofa::core::behavior::BaseMechanicalState* state,
        int index,
        double x,
        double y,
        double z,
        double qw,
        double qx,
        double qy,
        double qz)
    {
        if (!state)
        {
            m_lastError = "Mechanical state not found.";
            return false;
        }

        const auto pointCount = state->getSize();
        if (index < 0 || static_cast<sofa::Size>(index) >= pointCount)
        {
            m_lastError = "Mechanical index out of range.";
            return false;
        }

        auto* mechanicalObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>*>(state);
        if (mechanicalObject)
        {
            sofa::type::vector<double> position { x, y, z };
            mechanicalObject->forcePointPosition(static_cast<sofa::Index>(index), position);
            m_lastError.clear();
            return true;
        }

        auto* rigidObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3Types>*>(state);
        if (rigidObject)
        {
            auto* data = rigidObject->write(sofa::core::vec_id::write_access::position);
            auto& positions = *data->beginEdit();
            auto& coord = positions[static_cast<sofa::Index>(index)];
            coord.getCenter() = sofa::type::Vec3(x, y, z);
            coord.getOrientation() = sofa::type::Quat<SReal>(qx, qy, qz, qw);
            coord.getOrientation().normalize();
            data->endEdit();
            m_lastError.clear();
            return true;
        }

        m_lastError = "Mechanical state is neither Vec3 nor Rigid3 MechanicalObject.";
        return false;
    }

    bool setMechanicalPositions(const int* indices, const double* positions, int count)
    {
        auto* state = mechanicalState();
        if (!state)
        {
            m_lastError = "Mechanical state not found.";
            return false;
        }
        if (!indices || !positions || count < 0)
        {
            m_lastError = "Invalid mechanical positions input.";
            return false;
        }

        const auto pointCount = state->getSize();
        for (int item = 0; item < count; ++item)
        {
            if (indices[item] < 0 || static_cast<sofa::Size>(indices[item]) >= pointCount)
            {
                m_lastError = "Mechanical index out of range.";
                return false;
            }
        }

        auto* mechanicalObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>*>(state);
        if (mechanicalObject)
        {
            for (int item = 0; item < count; ++item)
            {
                const int offset = item * 3;
                sofa::type::vector<double> position {
                    positions[offset],
                    positions[offset + 1],
                    positions[offset + 2],
                };
                mechanicalObject->forcePointPosition(static_cast<sofa::Index>(indices[item]), position);
            }
            m_lastError.clear();
            return true;
        }

        auto* rigidObject =
            dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Rigid3Types>*>(state);
        if (rigidObject)
        {
            auto* data = rigidObject->write(sofa::core::vec_id::write_access::position);
            auto& rigidPositions = *data->beginEdit();
            for (int item = 0; item < count; ++item)
            {
                const int offset = item * 3;
                rigidPositions[static_cast<sofa::Index>(indices[item])].getCenter() = sofa::type::Vec3(
                    positions[offset],
                    positions[offset + 1],
                    positions[offset + 2]);
            }
            data->endEdit();
            m_lastError.clear();
            return true;
        }

        m_lastError = "Mechanical state is neither Vec3 nor Rigid3 MechanicalObject.";
        return false;
    }

    int mechanicalPositions(double* positions, int doubleCapacity)
    {
        auto* state = mechanicalState();
        if (!state)
        {
            m_lastError = "Mechanical state not found.";
            return 0;
        }

        const auto pointCount = state->getSize();
        const int required = static_cast<int>(pointCount * 3);
        if (!positions || doubleCapacity < required)
        {
            m_lastError = "Mechanical positions buffer too small.";
            return 0;
        }

        int offset = 0;
        for (sofa::Index index = 0; index < pointCount; ++index)
        {
            positions[offset++] = state->getPX(index);
            positions[offset++] = state->getPY(index);
            positions[offset++] = state->getPZ(index);
        }
        m_lastError.clear();
        return required;
    }

    int curvePointCount()
    {
        auto* state = namedMechanicalState("FramesMO");
        if (!state)
        {
            return 0;
        }
        return static_cast<int>(state->getSize());
    }

    int curvePoints(double* positions, int doubleCapacity)
    {
        auto* state = namedMechanicalState("FramesMO");
        if (!state)
        {
            m_lastError = "Curve mechanical state 'FramesMO' not found.";
            return 0;
        }

        const int required = static_cast<int>(state->getSize() * 3);
        if (!positions || doubleCapacity < required)
        {
            m_lastError = "Curve points buffer too small.";
            return 0;
        }

        int offset = 0;
        for (sofa::Index index = 0; index < state->getSize(); ++index)
        {
            positions[offset++] = state->getPX(index);
            positions[offset++] = state->getPY(index);
            positions[offset++] = state->getPZ(index);
        }
        m_lastError.clear();
        return required;
    }

    std::vector<TriangleIndices> surfaceTriangles()
    {
        auto* topology = meshTopology();
        if (!topology)
        {
            m_lastError = "Mesh topology not found.";
            return {};
        }

        std::map<TriangleIndices, std::pair<TriangleIndices, int>> faceCounts;
        const auto& tetrahedra = topology->getTetrahedra();
        if (!tetrahedra.empty())
        {
            for (const auto& tetra : tetrahedra)
            {
                addTetraFace(faceCounts, tetra[0], tetra[1], tetra[2]);
                addTetraFace(faceCounts, tetra[0], tetra[1], tetra[3]);
                addTetraFace(faceCounts, tetra[0], tetra[2], tetra[3]);
                addTetraFace(faceCounts, tetra[1], tetra[2], tetra[3]);
            }

            std::vector<TriangleIndices> result;
            for (const auto& [key, face] : faceCounts)
            {
                (void)key;
                if (face.second == 1)
                {
                    result.push_back(face.first);
                }
            }
            m_lastError.clear();
            return result;
        }

        const auto& triangles = topology->getTriangles();
        std::vector<TriangleIndices> result;
        result.reserve(triangles.size());
        for (const auto& triangle : triangles)
        {
            result.push_back(toTriangleIndices(triangle[0], triangle[1], triangle[2]));
        }
        m_lastError.clear();
        return result;
    }

    bool setContactProxy(double x, double y, double z, double radius, double stiffness)
    {
        const double position[] = { x, y, z };
        return setContactProxies(position, 1, radius, stiffness);
    }

    bool setContactProxies(const double* positions, int count, double radius, double stiffness)
    {
        if (radius <= 0.0)
        {
            m_lastError = "Contact proxy radius must be positive.";
            return false;
        }
        if (stiffness < 0.0)
        {
            m_lastError = "Contact proxy stiffness must be non-negative.";
            return false;
        }
        if (!positions || count <= 0)
        {
            m_lastError = "Contact proxy positions must not be empty.";
            return false;
        }
        if (gripperFingerMechanicalObject("LeftFinger") && gripperFingerMechanicalObject("RightFinger"))
        {
            m_lastError =
                "Scene uses ContactProxy/LeftFinger and RightFinger mesh rigs; use sofa_bridge_set_contact_proxy_poses.";
            return false;
        }

        m_contactProxies.clear();
        m_contactProxies.reserve(static_cast<size_t>(count));
        for (int index = 0; index < count; ++index)
        {
            const int offset = index * 3;
            m_contactProxies.push_back(ContactProxy {
                positions[offset],
                positions[offset + 1],
                positions[offset + 2],
                radius,
                stiffness,
            });
        }
        m_contactProxy = m_contactProxies.front();
        if (!syncContactProxySceneObject())
        {
            return false;
        }
        m_lastContactFeedback = computeContactFeedback();
        m_lastError.clear();
        return true;
    }

    bool setContactProxyPoses(const double* pose7, int count, double probeRadius, double stiffness)
    {
        if (probeRadius <= 0.0)
        {
            m_lastError = "Contact proxy probe radius must be positive.";
            return false;
        }
        if (stiffness < 0.0)
        {
            m_lastError = "Contact proxy stiffness must be non-negative.";
            return false;
        }
        if (!pose7 || count != 2)
        {
            m_lastError = "setContactProxyPoses requires pose7 with exactly two gripper entries (left, right).";
            return false;
        }
        auto* left = gripperFingerMechanicalObject("LeftFinger");
        auto* right = gripperFingerMechanicalObject("RightFinger");
        if (!left || !right)
        {
            m_lastError = "Gripper mesh nodes (ContactProxy/LeftFinger/state, RightFinger/state) not found.";
            return false;
        }
        if (m_leftFingerRest.empty())
        {
            captureFingerRest(left, m_leftFingerRest);
            captureFingerRest(right, m_rightFingerRest);
        }
        m_contactProxies.clear();
        m_contactProxy.stiffness = stiffness;
        m_contactProxy.radius = probeRadius;
        m_contactProxy.x = pose7[0];
        m_contactProxy.y = pose7[1];
        m_contactProxy.z = pose7[2];

        applyRigidTransformToMechanical(left, m_leftFingerRest, pose7);
        applyRigidTransformToMechanical(right, m_rightFingerRest, pose7 + 7);

        m_lastContactFeedback = computeContactFeedback();
        m_lastError.clear();
        return true;
    }

    ContactProxy contactProxy() const
    {
        return m_contactProxy;
    }

    ContactFeedback contactFeedback()
    {
        m_lastContactFeedback = computeContactFeedback();
        return m_lastContactFeedback;
    }

    const char* lastError() const
    {
        return m_lastError.c_str();
    }

private:
    void configureSofaPaths()
    {
        const auto prefix = m_sofaPrefix.string();
        const auto bin = (m_sofaPrefix / "bin").string();
        const auto libraryBin = (m_sofaPrefix / "Library" / "bin").string();
        const auto data = (m_sofaPrefix / "share" / "sofa").string();
        const auto examples = (m_sofaPrefix / "share" / "sofa" / "examples").string();

        const char* existingPath = std::getenv("PATH");
        const std::string path = bin + ";" + libraryBin + ";" + (existingPath ? existingPath : "");

        _putenv_s("PATH", path.c_str());
        _putenv_s("SOFA_ROOT", prefix.c_str());

        sofa::helper::Utils::setSofaCustomPathPrefix(prefix);
        sofa::helper::system::PluginRepository.addFirstPath(bin);
        sofa::helper::system::DataRepository.addFirstPath(data);
        sofa::helper::system::DataRepository.addFirstPath(examples);
    }

    void unload()
    {
        m_leftFingerRest.clear();
        m_rightFingerRest.clear();
        if (m_root)
        {
            sofa::simulation::node::unload(m_root);
            m_root.reset();
        }
    }

    sofa::core::behavior::BaseMechanicalState* mechanicalState()
    {
        if (!m_root)
        {
            return nullptr;
        }
        return m_root->getTreeObject<sofa::core::behavior::BaseMechanicalState>();
    }

    sofa::core::behavior::BaseMechanicalState* namedMechanicalState(const char* name)
    {
        if (!m_root || !name)
        {
            return nullptr;
        }

        const auto states = m_root->getTreeObjects<sofa::core::behavior::BaseMechanicalState>();
        for (auto* state : states)
        {
            if (state && state->getName() == name)
            {
                return state;
            }
        }
        return nullptr;
    }

    sofa::core::behavior::BaseMechanicalState* softBodyMechanicalState()
    {
        if (!m_root)
        {
            return nullptr;
        }
        if (auto* fem = m_root->getTreeNode("FEM"))
        {
            if (auto* object = fem->getObject("state"))
            {
                if (auto* state = dynamic_cast<sofa::core::behavior::BaseMechanicalState*>(object))
                {
                    return state;
                }
            }
        }
        return mechanicalState();
    }

    sofa::core::topology::BaseMeshTopology* meshTopology()
    {
        if (!m_root)
        {
            return nullptr;
        }
        return m_root->getTreeObject<sofa::core::topology::BaseMeshTopology>();
    }

    sofa::simulation::Node* contactProxyNode()
    {
        return m_root ? m_root->getTreeNode("ContactProxy") : nullptr;
    }

    sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>* contactProxyMechanicalObject()
    {
        auto* node = contactProxyNode();
        if (!node)
        {
            return nullptr;
        }

        auto* object = node->getObject("proxyState");
        return dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>*>(object);
    }

    sofa::component::collision::geometry::SphereCollisionModel<sofa::defaulttype::Vec3Types>* contactProxySphereModel()
    {
        auto* node = contactProxyNode();
        if (!node)
        {
            return nullptr;
        }

        auto* object = node->getObject("proxySphere");
        return dynamic_cast<sofa::component::collision::geometry::SphereCollisionModel<sofa::defaulttype::Vec3Types>*>(object);
    }

    sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>* gripperFingerMechanicalObject(
        const char* childName)
    {
        auto* parent = contactProxyNode();
        if (!parent)
        {
            return nullptr;
        }
        auto* fingerNode = parent->getChild(childName);
        if (!fingerNode)
        {
            return nullptr;
        }
        auto* object = fingerNode->getObject("state");
        return dynamic_cast<sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>*>(object);
    }

    static void captureFingerRest(
        sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>* mo,
        std::vector<std::array<double, 3>>& out)
    {
        const auto n = mo->getSize();
        out.resize(static_cast<size_t>(n));
        for (sofa::Index i = 0; i < n; ++i)
        {
            out[static_cast<size_t>(i)] = { mo->getPX(i), mo->getPY(i), mo->getPZ(i) };
        }
    }

    static void applyRigidTransformToMechanical(
        sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>* mo,
        const std::vector<std::array<double, 3>>& rest,
        const double* pose7)
    {
        double rotation[9];
        quatToRotation9(pose7[3], pose7[4], pose7[5], pose7[6], rotation);
        const double tx = pose7[0];
        const double ty = pose7[1];
        const double tz = pose7[2];
        for (size_t i = 0; i < rest.size(); ++i)
        {
            double wx = 0.0;
            double wy = 0.0;
            double wz = 0.0;
            transformRestPoint(rest[i][0], rest[i][1], rest[i][2], rotation, tx, ty, tz, wx, wy, wz);
            sofa::type::vector<double> pos { wx, wy, wz };
            mo->forcePointPosition(static_cast<sofa::Index>(i), pos);
        }
    }

    bool syncContactProxySceneObject()
    {
        auto* mechanicalObject = contactProxyMechanicalObject();
        if (!mechanicalObject)
        {
            // Older scenes do not contain a SOFA collision proxy. Keep distance-only
            // feedback working for those scenes.
            return true;
        }

        const auto proxyPointCount = mechanicalObject->getSize();
        if (static_cast<sofa::Size>(m_contactProxies.size()) > proxyPointCount)
        {
            m_lastError = "ContactProxy/proxyState does not contain enough points for requested proxies.";
            return false;
        }

        for (size_t index = 0; index < m_contactProxies.size(); ++index)
        {
            const auto& proxy = m_contactProxies[index];
            sofa::type::vector<double> position {
                proxy.x,
                proxy.y,
                proxy.z,
            };
            mechanicalObject->forcePointPosition(static_cast<sofa::Index>(index), position);
        }

        if (auto* sphereModel = contactProxySphereModel())
        {
            sphereModel->d_defaultRadius.setValue(static_cast<SReal>(m_contactProxy.radius));
        }

        return true;
    }

    ContactFeedback computeContactFeedback()
    {
        ContactFeedback feedback;
        if (!m_leftFingerRest.empty() && gripperFingerMechanicalObject("LeftFinger")
            && gripperFingerMechanicalObject("RightFinger"))
        {
            return computeContactFeedbackGripperMesh();
        }

        auto* state = softBodyMechanicalState();
        if (!state)
        {
            return feedback;
        }

        const auto pointCount = state->getSize();
        double closestDistanceSq = std::numeric_limits<double>::max();
        for (sofa::Index index = 0; index < pointCount; ++index)
        {
            const double px = state->getPX(index);
            const double py = state->getPY(index);
            const double pz = state->getPZ(index);
            for (const auto& proxy : activeContactProxies())
            {
                const double dx = px - proxy.x;
                const double dy = py - proxy.y;
                const double dz = pz - proxy.z;
                const double distanceSq = dx * dx + dy * dy + dz * dz;
                const double distance = std::sqrt(distanceSq);
                if (distanceSq < closestDistanceSq)
                {
                    closestDistanceSq = distanceSq;
                    feedback.closestX = px;
                    feedback.closestY = py;
                    feedback.closestZ = pz;
                }

                const double penetration = proxy.radius - distance;
                if (penetration > 0.0)
                {
                    feedback.active = 1;
                    ++feedback.count;
                    feedback.maxPenetration = std::max(feedback.maxPenetration, penetration);
                }
            }
        }

        feedback.forceNorm = feedback.maxPenetration * m_contactProxy.stiffness;
        return feedback;
    }

    ContactFeedback computeContactFeedbackGripperMesh()
    {
        ContactFeedback feedback;
        auto* femState = softBodyMechanicalState();
        auto* left = gripperFingerMechanicalObject("LeftFinger");
        auto* right = gripperFingerMechanicalObject("RightFinger");
        if (!femState || !left || !right)
        {
            return feedback;
        }

        std::vector<std::array<double, 3>> gripperPoints;
        const auto appendPoints =
            [&gripperPoints](sofa::component::statecontainer::MechanicalObject<sofa::defaulttype::Vec3Types>* mo) {
                const auto n = mo->getSize();
                for (sofa::Index i = 0; i < n; ++i)
                {
                    gripperPoints.push_back({ mo->getPX(i), mo->getPY(i), mo->getPZ(i) });
                }
            };
        appendPoints(left);
        appendPoints(right);
        if (gripperPoints.empty())
        {
            return feedback;
        }

        const double threshold = m_contactProxy.radius;
        const auto pointCount = femState->getSize();
        double closestDistanceSq = std::numeric_limits<double>::max();
        for (sofa::Index index = 0; index < pointCount; ++index)
        {
            const double px = femState->getPX(index);
            const double py = femState->getPY(index);
            const double pz = femState->getPZ(index);
            double minDistSq = std::numeric_limits<double>::max();
            for (const auto& g : gripperPoints)
            {
                const double dx = px - g[0];
                const double dy = py - g[1];
                const double dz = pz - g[2];
                minDistSq = std::min(minDistSq, dx * dx + dy * dy + dz * dz);
            }
            const double distance = std::sqrt(minDistSq);
            if (minDistSq < closestDistanceSq)
            {
                closestDistanceSq = minDistSq;
                feedback.closestX = px;
                feedback.closestY = py;
                feedback.closestZ = pz;
            }
            const double penetration = threshold - distance;
            if (penetration > 0.0)
            {
                feedback.active = 1;
                ++feedback.count;
                feedback.maxPenetration = std::max(feedback.maxPenetration, penetration);
            }
        }

        feedback.forceNorm = feedback.maxPenetration * m_contactProxy.stiffness;
        return feedback;
    }

    const std::vector<ContactProxy>& activeContactProxies() const
    {
        return m_contactProxies.empty() ? m_singleContactProxyView : m_contactProxies;
    }

    static TriangleIndices toTriangleIndices(sofa::Index a, sofa::Index b, sofa::Index c)
    {
        return {
            static_cast<int>(a),
            static_cast<int>(b),
            static_cast<int>(c),
        };
    }

    static TriangleIndices sortedTriangleKey(sofa::Index a, sofa::Index b, sofa::Index c)
    {
        TriangleIndices key = toTriangleIndices(a, b, c);
        std::sort(key.begin(), key.end());
        return key;
    }

    static void addTetraFace(
        std::map<TriangleIndices, std::pair<TriangleIndices, int>>& faceCounts,
        sofa::Index a,
        sofa::Index b,
        sofa::Index c)
    {
        const auto key = sortedTriangleKey(a, b, c);
        auto& entry = faceCounts[key];
        if (entry.second == 0)
        {
            entry.first = toTriangleIndices(a, b, c);
        }
        ++entry.second;
    }

    std::filesystem::path m_sofaPrefix;
    sofa::simulation::Node::SPtr m_root;
    std::string m_lastError;
    ContactProxy m_contactProxy;
    std::vector<ContactProxy> m_contactProxies;
    const std::vector<ContactProxy> m_singleContactProxyView { m_contactProxy };
    ContactFeedback m_lastContactFeedback;
    std::vector<std::array<double, 3>> m_leftFingerRest;
    std::vector<std::array<double, 3>> m_rightFingerRest;
    bool m_initialized { false };
};

SofaBridge* asBridge(SofaBridgeHandle handle)
{
    return static_cast<SofaBridge*>(handle);
}
}

extern "C"
{
SOFA_BRIDGE_API SofaBridgeHandle sofa_bridge_create(const char* sofa_prefix)
{
    try
    {
        const std::filesystem::path prefix =
            sofa_prefix ? std::filesystem::path(sofa_prefix)
                        : std::filesystem::path("D:/Labworks/Project_Issac/sofa-master/.pixi/envs/minimal");
        return new SofaBridge(prefix);
    }
    catch (...)
    {
        return nullptr;
    }
}

SOFA_BRIDGE_API void sofa_bridge_destroy(SofaBridgeHandle handle)
{
    delete asBridge(handle);
}

SOFA_BRIDGE_API int sofa_bridge_load_scene(SofaBridgeHandle handle, const char* scene_path)
{
    if (!handle || !scene_path)
    {
        return 0;
    }
    try
    {
        return asBridge(handle)->loadScene(scene_path) ? 1 : 0;
    }
    catch (const std::exception& e)
    {
        (void)e;
        return 0;
    }
}

SOFA_BRIDGE_API int sofa_bridge_step(SofaBridgeHandle handle, int steps)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->step(steps) ? 1 : 0;
}

SOFA_BRIDGE_API double sofa_bridge_get_time(SofaBridgeHandle handle)
{
    return handle ? asBridge(handle)->time() : 0.0;
}

SOFA_BRIDGE_API int sofa_bridge_set_dt(SofaBridgeHandle handle, double dt)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->setDt(dt) ? 1 : 0;
}

SOFA_BRIDGE_API double sofa_bridge_get_dt(SofaBridgeHandle handle)
{
    return handle ? asBridge(handle)->dt() : 0.0;
}

SOFA_BRIDGE_API int sofa_bridge_set_gravity(SofaBridgeHandle handle, double x, double y, double z)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->setGravity(x, y, z) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_gravity(SofaBridgeHandle handle, double* x, double* y, double* z)
{
    if (!handle || !x || !y || !z)
    {
        return 0;
    }
    return asBridge(handle)->gravity(*x, *y, *z) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_mechanical_size(SofaBridgeHandle handle)
{
    return handle ? asBridge(handle)->mechanicalSize() : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_mechanical_position(
    SofaBridgeHandle handle,
    int index,
    double* x,
    double* y,
    double* z)
{
    if (!handle || !x || !y || !z)
    {
        return 0;
    }
    return asBridge(handle)->mechanicalPosition(index, *x, *y, *z) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_mechanical_position(
    SofaBridgeHandle handle,
    int index,
    double x,
    double y,
    double z)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->setMechanicalPosition(index, x, y, z) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_mechanical_pose(
    SofaBridgeHandle handle,
    int index,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->setMechanicalPose(index, x, y, z, qw, qx, qy, qz) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_named_mechanical_pose(
    SofaBridgeHandle handle,
    const char* state_name,
    int index,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz)
{
    if (!handle || !state_name)
    {
        return 0;
    }
    return asBridge(handle)->setNamedMechanicalPose(state_name, index, x, y, z, qw, qx, qy, qz) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_mechanical_positions(
    SofaBridgeHandle handle,
    const int* indices,
    const double* positions,
    int count)
{
    if (!handle || !indices || !positions || count < 0)
    {
        return 0;
    }
    return asBridge(handle)->setMechanicalPositions(indices, positions, count) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_mechanical_positions(
    SofaBridgeHandle handle,
    double* positions,
    int double_capacity)
{
    if (!handle || !positions || double_capacity <= 0)
    {
        return 0;
    }
    return asBridge(handle)->mechanicalPositions(positions, double_capacity);
}

SOFA_BRIDGE_API int sofa_bridge_get_curve_point_count(SofaBridgeHandle handle)
{
    return handle ? asBridge(handle)->curvePointCount() : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_curve_points(
    SofaBridgeHandle handle,
    double* positions,
    int double_capacity)
{
    if (!handle || !positions || double_capacity <= 0)
    {
        return 0;
    }
    return asBridge(handle)->curvePoints(positions, double_capacity);
}

SOFA_BRIDGE_API int sofa_bridge_get_surface_triangle_count(SofaBridgeHandle handle)
{
    if (!handle)
    {
        return 0;
    }
    return static_cast<int>(asBridge(handle)->surfaceTriangles().size());
}

SOFA_BRIDGE_API int sofa_bridge_get_surface_triangles(
    SofaBridgeHandle handle,
    int* indices,
    int index_capacity)
{
    if (!handle || !indices || index_capacity <= 0)
    {
        return 0;
    }

    const auto triangles = asBridge(handle)->surfaceTriangles();
    const int required = static_cast<int>(triangles.size() * 3);
    if (index_capacity < required)
    {
        return 0;
    }

    int offset = 0;
    for (const auto& triangle : triangles)
    {
        indices[offset++] = triangle[0];
        indices[offset++] = triangle[1];
        indices[offset++] = triangle[2];
    }
    return required;
}

SOFA_BRIDGE_API int sofa_bridge_set_contact_proxy(
    SofaBridgeHandle handle,
    double x,
    double y,
    double z,
    double radius,
    double stiffness)
{
    if (!handle)
    {
        return 0;
    }
    return asBridge(handle)->setContactProxy(x, y, z, radius, stiffness) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_contact_proxies(
    SofaBridgeHandle handle,
    const double* positions,
    int count,
    double radius,
    double stiffness)
{
    if (!handle || !positions || count <= 0)
    {
        return 0;
    }
    return asBridge(handle)->setContactProxies(positions, count, radius, stiffness) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_set_contact_proxy_poses(
    SofaBridgeHandle handle,
    const double* pose7,
    int count,
    double probe_radius,
    double stiffness)
{
    if (!handle || !pose7 || count != 2)
    {
        return 0;
    }
    return asBridge(handle)->setContactProxyPoses(pose7, count, probe_radius, stiffness) ? 1 : 0;
}

SOFA_BRIDGE_API int sofa_bridge_get_contact_proxy(
    SofaBridgeHandle handle,
    double* x,
    double* y,
    double* z,
    double* radius,
    double* stiffness)
{
    if (!handle || !x || !y || !z || !radius || !stiffness)
    {
        return 0;
    }
    const auto proxy = asBridge(handle)->contactProxy();
    *x = proxy.x;
    *y = proxy.y;
    *z = proxy.z;
    *radius = proxy.radius;
    *stiffness = proxy.stiffness;
    return 1;
}

SOFA_BRIDGE_API int sofa_bridge_get_contact_feedback(
    SofaBridgeHandle handle,
    int* active,
    int* count,
    double* force_norm,
    double* max_penetration,
    double* closest_x,
    double* closest_y,
    double* closest_z)
{
    if (!handle || !active || !count || !force_norm || !max_penetration || !closest_x || !closest_y || !closest_z)
    {
        return 0;
    }
    const auto feedback = asBridge(handle)->contactFeedback();
    *active = feedback.active;
    *count = feedback.count;
    *force_norm = feedback.forceNorm;
    *max_penetration = feedback.maxPenetration;
    *closest_x = feedback.closestX;
    *closest_y = feedback.closestY;
    *closest_z = feedback.closestZ;
    return 1;
}

SOFA_BRIDGE_API const char* sofa_bridge_get_last_error(SofaBridgeHandle handle)
{
    return handle ? asBridge(handle)->lastError() : "Invalid SofaBridge handle.";
}
}
