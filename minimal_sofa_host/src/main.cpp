#include <sofa/helper/system/FileRepository.h>
#include <sofa/helper/Utils.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/common/init.h>
#include <sofa/simulation/graph/init.h>

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace
{
void addPathToProcessEnvironment(const std::filesystem::path& binDir)
{
    const std::string bin = binDir.string();
    const char* existingPath = std::getenv("PATH");
    const std::string nextPath = bin + ";" + (existingPath ? existingPath : "");
    _putenv_s("PATH", nextPath.c_str());
}

void configureSofaPaths(const std::filesystem::path& sofaPrefix)
{
    const auto prefix = sofaPrefix.string();
    const auto bin = (sofaPrefix / "bin").string();
    const auto data = (sofaPrefix / "share" / "sofa").string();
    const auto examples = (sofaPrefix / "share" / "sofa" / "examples").string();

    _putenv_s("SOFA_ROOT", prefix.c_str());
    sofa::helper::Utils::setSofaCustomPathPrefix(prefix);
    sofa::helper::system::PluginRepository.addFirstPath(bin);
    sofa::helper::system::DataRepository.addFirstPath(data);
    sofa::helper::system::DataRepository.addFirstPath(examples);
}

void printBoundingBox(sofa::simulation::Node* root)
{
    SReal minBBox[3] {};
    SReal maxBBox[3] {};
    sofa::simulation::node::computeBBox(root, minBBox, maxBBox, true);

    std::cout << "bbox.min=(" << minBBox[0] << ", " << minBBox[1] << ", " << minBBox[2] << ") "
              << "bbox.max=(" << maxBBox[0] << ", " << maxBBox[1] << ", " << maxBBox[2] << ")\n";
}

void printMechanicalState(sofa::simulation::Node* root)
{
    auto* state = root->getTreeObject<sofa::core::behavior::BaseMechanicalState>();
    if (!state)
    {
        std::cout << "mechanical_state=<not found>\n";
        return;
    }

    const sofa::Size size = state->vSize(nullptr, sofa::core::vec_id::read_access::position);
    std::cout << "mechanical_state.size=" << size;
    if (size > 0)
    {
        const sofa::Index sampleIndex = size > 1 ? 1 : 0;
        std::cout << " sample[" << sampleIndex << "]=(" << state->getPX(sampleIndex) << ", "
                  << state->getPY(sampleIndex) << ", " << state->getPZ(sampleIndex) << ")";
    }
    std::cout << '\n';
}
}

int main(int argc, char** argv)
{
    const std::filesystem::path scenePath =
        argc > 1 ? std::filesystem::path(argv[1])
                 : std::filesystem::path("D:/Labworks/Project_Issac/verify_sofa_minimal.scn");
    const int steps = argc > 2 ? std::stoi(argv[2]) : 10;
    const std::filesystem::path sofaPrefix =
        argc > 3 ? std::filesystem::path(argv[3])
                 : std::filesystem::path("D:/Labworks/Project_Issac/sofa-master/.pixi/envs/minimal");

    if (!std::filesystem::exists(scenePath))
    {
        std::cerr << "Scene file does not exist: " << scenePath.string() << '\n';
        return 2;
    }

    addPathToProcessEnvironment(sofaPrefix / "bin");
    addPathToProcessEnvironment(sofaPrefix / "Library" / "bin");
    configureSofaPaths(sofaPrefix);

    sofa::simulation::common::init();
    sofa::simulation::graph::init();

    auto root = sofa::simulation::node::load(scenePath.string());
    if (!root)
    {
        std::cerr << "Failed to load SOFA scene: " << scenePath.string() << '\n';
        sofa::simulation::graph::cleanup();
        sofa::simulation::common::cleanup();
        return 3;
    }

    sofa::simulation::node::initRoot(root.get());

    std::cout << "Loaded scene: " << scenePath.string() << '\n';
    std::cout << "dt=" << root->getDt() << " initial_time=" << root->getTime() << '\n';
    printBoundingBox(root.get());
    printMechanicalState(root.get());

    for (int i = 0; i < steps; ++i)
    {
        sofa::simulation::node::animate(root.get(), root->getDt());
    }

    std::cout << "After " << steps << " steps: time=" << root->getTime() << '\n';
    printBoundingBox(root.get());
    printMechanicalState(root.get());

    sofa::simulation::node::unload(root);
    sofa::simulation::graph::cleanup();
    sofa::simulation::common::cleanup();
    return 0;
}
