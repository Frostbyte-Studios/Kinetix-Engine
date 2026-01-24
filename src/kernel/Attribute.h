#pragma once

#include <glm/glm.hpp>
#include <any>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <vector>
#include <stdexcept>

namespace kinetix {

/**
 * @brief Defines where an attribute lives in the geometry hierarchy.
 * 
 * - Point: One value per point (e.g., P, N, Cd)
 * - Primitive: One value per face/primitive
 * - Vertex: One value per vertex (corner of a face)
 * - Detail: One value for the entire geometry (global)
 */
enum class AttributeScope {
    Point,
    Primitive,
    Vertex,
    Detail
};

/**
 * @brief Type-erased container for attribute data.
 * 
 * Supports common types: float, int, glm::vec2, glm::vec3, glm::vec4.
 * Uses std::any for type-safe storage with runtime type checking.
 */
class Attribute {
public:
    Attribute() = default;
    
    template<typename T>
    Attribute(const std::string& name, AttributeScope scope, size_t size = 0)
        : m_name(name), m_scope(scope), m_typeIndex(typeid(T)) {
        m_data = std::vector<T>(size);
    }

    /// Returns the attribute name.
    const std::string& name() const { return m_name; }

    /// Returns the attribute scope.
    AttributeScope scope() const { return m_scope; }

    /// Returns the type index for runtime type checking.
    std::type_index typeIndex() const { return m_typeIndex; }

    /// Returns the number of elements.
    template<typename T>
    size_t size() const {
        return std::any_cast<const std::vector<T>&>(m_data).size();
    }

    /// Resizes the attribute data.
    template<typename T>
    void resize(size_t newSize) {
        std::any_cast<std::vector<T>&>(m_data).resize(newSize);
    }

    /// Gets a reference to the data vector.
    template<typename T>
    std::vector<T>& data() {
        return std::any_cast<std::vector<T>&>(m_data);
    }

    /// Gets a const reference to the data vector.
    template<typename T>
    const std::vector<T>& data() const {
        return std::any_cast<const std::vector<T>&>(m_data);
    }

    /// Gets a single value at an index.
    template<typename T>
    T& get(size_t index) {
        return std::any_cast<std::vector<T>&>(m_data)[index];
    }

    /// Gets a single value at an index (const).
    template<typename T>
    const T& get(size_t index) const {
        return std::any_cast<const std::vector<T>&>(m_data)[index];
    }

    /// Sets a single value at an index.
    template<typename T>
    void set(size_t index, const T& value) {
        std::any_cast<std::vector<T>&>(m_data)[index] = value;
    }

private:
    std::string m_name;
    AttributeScope m_scope = AttributeScope::Point;
    std::type_index m_typeIndex = typeid(void);
    std::any m_data;
};

/**
 * @brief Manages a collection of named attributes.
 * 
 * Provides Houdini-like attribute access patterns:
 *   attribs.create<glm::vec3>("Cd", AttributeScope::Point, numPoints);
 *   attribs.get<glm::vec3>("Cd", ptnum) = {1, 0, 0};
 */
class AttributeSet {
public:
    /// Creates a new attribute with the given type, scope, and initial size.
    template<typename T>
    Attribute& create(const std::string& name, AttributeScope scope, size_t size = 0) {
        auto key = makeKey(name, scope);
        m_attributes[key] = Attribute(name, scope, size);
        m_attributes[key].resize<T>(size);
        return m_attributes[key];
    }

    /// Checks if an attribute exists.
    bool has(const std::string& name, AttributeScope scope) const {
        return m_attributes.find(makeKey(name, scope)) != m_attributes.end();
    }

    /// Gets a reference to an existing attribute.
    Attribute& get(const std::string& name, AttributeScope scope) {
        auto it = m_attributes.find(makeKey(name, scope));
        if (it == m_attributes.end()) {
            throw std::runtime_error("Attribute not found: " + name);
        }
        return it->second;
    }

    /// Gets a const reference to an existing attribute.
    const Attribute& get(const std::string& name, AttributeScope scope) const {
        auto it = m_attributes.find(makeKey(name, scope));
        if (it == m_attributes.end()) {
            throw std::runtime_error("Attribute not found: " + name);
        }
        return it->second;
    }

    /// Removes an attribute.
    void remove(const std::string& name, AttributeScope scope) {
        m_attributes.erase(makeKey(name, scope));
    }

    /// Returns all attribute names for a given scope.
    std::vector<std::string> names(AttributeScope scope) const {
        std::vector<std::string> result;
        for (const auto& [key, attr] : m_attributes) {
            if (attr.scope() == scope) {
                result.push_back(attr.name());
            }
        }
        return result;
    }

    /// Clears all attributes.
    void clear() { m_attributes.clear(); }

private:
    std::string makeKey(const std::string& name, AttributeScope scope) const {
        return std::to_string(static_cast<int>(scope)) + ":" + name;
    }

    std::unordered_map<std::string, Attribute> m_attributes;
};

} // namespace kinetix
