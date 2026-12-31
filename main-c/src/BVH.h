#pragma once

#include <glm/glm.hpp>
#include <vector>

#include <limits>

struct AABB {
    glm::vec3 min{std::numeric_limits<float>::max()};
    glm::vec3 max{std::numeric_limits<float>::lowest()};

    void expand(const glm::vec3& point);
    void expand(const AABB& other);

    glm::vec3 center() const;
    float surfaceArea() const;
    bool intersects(const AABB& other) const;
    AABB transform(const glm::mat3& orientation,const glm::vec3& position) const;
};

struct BVHNode {
    AABB bounds;

    int left = -1;
    int right = -1;

    int firstTriangle = 0;
    int triangleCount = 0;

    bool isLeaf() const;
};

struct Triangle {
    glm::vec3 a;
    glm::vec3 b;
    glm::vec3 c;

    glm::vec3 centroid() const;
};

using TriangleMesh = std::vector<Triangle>;

class BVH {
public:
    std::vector<BVHNode> nodes;
    std::vector<int> triangleIndices;

    void build(const TriangleMesh& mesh);

private:
    int buildRecursive(const TriangleMesh& mesh, int start, int end);
};