#pragma once

#include <glm/glm.hpp>
#include <vector>
#include "BVH.h"
//CONSTANTS
const float gravity = 9.81f;
const float rho0 = 1.225f;              // Sea-level air density (kg/m^3)
const float scaleHeight = 8500.0f;      // Atmosphere scale height (m)
const float dragCoefficient = 2.0f;

struct Triangle {
    glm::vec3 a;
    glm::vec3 b;
    glm::vec3 c;
};


using TriangleMesh = std::vector<Triangle>;

class PhysicsObject {
public:
    float mass;

    glm::vec3 position{0.0f};
    glm::vec3 velocity{0.0f};
    glm::vec3 acceleration{0.0f};

    glm::mat3 orientation{1.0f};
    glm::vec3 angularVelocity{0.0f}; //make world for now, if nescesery turn local later. 

    TriangleMesh mesh;
    BVH bvh;

    AABB getWorldBounds() const;
    glm::vec3 localToWorld(const glm::vec3& point) const;

    PhysicsObject(float mass, const TriangleMesh& mesh);

    glm::vec3 calculateCenterOfMass() const;
    float projectedTriangleArea(bool isClosedConvexMesh, glm::vec3 direction) const;
    float lowestPoint() const;
    void updateObject(float dt);
};

