#include "Collision.h"

std::vector<Contact> checkGroundCollision(
    const PhysicsObject& object, float height){

    //
    // #Task 9
    // Create an empty vector of contacts.
    // Check whether the BVH is empty.
    // Start recursive traversal at index 0.
    // Return the vector of contacts.
    //
}

void checkGroundRecursive(
    const PhysicsObject& object, std::size_t index,
    float height, std::vector<Contact>& contacts){

    //
    // #Task 10
    // Retrieve the current node.
    // Transform its bounding box into world space.
    // Return if the bounding box is entirely above ground.
    // If internal, recursively visit both children.
    // If leaf, iterate through its triangles and vertices.
    // Generate contacts for vertices at or below ground.
    // Avoid duplicate contacts.
    //
}