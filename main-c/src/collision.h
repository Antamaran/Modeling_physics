#pragma once

#include "PhysicsObject.h"
#include <vector>
#include <cstddef>

struct Contact{
    glm::vec3 contactPoint;
    glm::vec3 normal;
    float depth;
};

std::vector<Contact> checkGroundCollision(const PhysicsObject& object, float height);

void checkGroundRecursive(const PhysicsObject& object, std::size_t index, float height, std::vector<Contact>& contacts);