#include "constraints.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>

namespace vpk {

bool ConstraintManager::loadFromFile(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Warning: Could not open constraints file: " << filename << std::endl;
        return false;
    }
    
    constraints.clear();
    std::string line;
    int lineNum = 0;
    
    while (std::getline(file, line)) {
        lineNum++;
        
        // Пропуск пустых строк и комментариев
        if (line.empty() || line[0] == '#') {
            continue;
        }
        
        std::istringstream iss(line);
        std::string typeStr;
        iss >> typeStr;
        
        if (typeStr == "FIXED") {
            // Формат: FIXED x y
            double x, y;
            if (iss >> x >> y) {
                constraints.emplace_back(ConstraintType::FIXED_POINT, Point(x, y));
                params.useFixedPoints = true;
                std::cout << "  Loaded fixed point: (" << x << ", " << y << ")" << std::endl;
            }
        }
        else if (typeStr == "X_GT") {
            // Формат: X_GT value
            double value;
            if (iss >> value) {
                constraints.emplace_back(ConstraintType::INEQUALITY_X_GT, value);
                params.useInequalities = true;
                std::cout << "  Loaded constraint: X > " << value << std::endl;
            }
        }
        else if (typeStr == "X_LT") {
            // Формат: X_LT value
            double value;
            if (iss >> value) {
                constraints.emplace_back(ConstraintType::INEQUALITY_X_LT, value);
                params.useInequalities = true;
                std::cout << "  Loaded constraint: X < " << value << std::endl;
            }
        }
        else if (typeStr == "Y_GT") {
            // Формат: Y_GT value
            double value;
            if (iss >> value) {
                constraints.emplace_back(ConstraintType::INEQUALITY_Y_GT, value);
                params.useInequalities = true;
                std::cout << "  Loaded constraint: Y > " << value << std::endl;
            }
        }
        else if (typeStr == "Y_LT") {
            // Формат: Y_LT value
            double value;
            if (iss >> value) {
                constraints.emplace_back(ConstraintType::INEQUALITY_Y_LT, value);
                params.useInequalities = true;
                std::cout << "  Loaded constraint: Y < " << value << std::endl;
            }
        }
        else if (typeStr == "STEP") {
            // Формат: STEP value
            double value;
            if (iss >> value) {
                params.stepSize = value;
                std::cout << "  Set step size: " << value << std::endl;
            }
        }
    }
    
    file.close();
    
    if (constraints.empty()) {
        std::cout << "No constraints loaded from file." << std::endl;
    } else {
        std::cout << "Loaded " << constraints.size() << " constraints from " << filename << std::endl;
    }
    
    return true;
}

bool ConstraintManager::saveToFile(const std::string& filename) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return false;
    }
    
    file << "# Constraints file\n";
    file << "# Format: TYPE parameters\n\n";
    
    for (const auto& constraint : constraints) {
        switch (constraint.type) {
            case ConstraintType::FIXED_POINT:
                file << "FIXED " << constraint.point.x << " " << constraint.point.y << "\n";
                break;
            case ConstraintType::INEQUALITY_X_GT:
                file << "X_GT " << constraint.value1 << "\n";
                break;
            case ConstraintType::INEQUALITY_X_LT:
                file << "X_LT " << constraint.value1 << "\n";
                break;
            case ConstraintType::INEQUALITY_Y_GT:
                file << "Y_GT " << constraint.value1 << "\n";
                break;
            case ConstraintType::INEQUALITY_Y_LT:
                file << "Y_LT " << constraint.value1 << "\n";
                break;
            default:
                break;
        }
    }
    
    if (params.stepSize != 0.01) {
        file << "\n# Step size for inequalities\n";
        file << "STEP " << params.stepSize << "\n";
    }
    
    file.close();
    return true;
}

void ConstraintManager::addConstraint(const Constraint& constraint) {
    constraints.push_back(constraint);
    
    // Обновляем параметры
    if (constraint.type == ConstraintType::FIXED_POINT) {
        params.useFixedPoints = true;
    } else {
        params.useInequalities = true;
    }
}

void ConstraintManager::applyConstraints(std::vector<Point>& trajectory) const {
    if (!params.useInequalities) {
        return;
    }
    
    for (auto& point : trajectory) {
        point = correctPoint(point);
    }
}

bool ConstraintManager::isFixedPoint(const Point& p, double tolerance) const {
    for (const auto& constraint : constraints) {
        if (constraint.type == ConstraintType::FIXED_POINT) {
            if (std::abs(constraint.point.x - p.x) < tolerance &&
                std::abs(constraint.point.y - p.y) < tolerance) {
                return true;
            }
        }
    }
    return false;
}

bool ConstraintManager::satisfiesInequalities(const Point& p) const {
    for (const auto& constraint : constraints) {
        switch (constraint.type) {
            case ConstraintType::INEQUALITY_X_GT:
                if (!(p.x > constraint.value1)) return false;
                break;
            case ConstraintType::INEQUALITY_X_LT:
                if (!(p.x < constraint.value1)) return false;
                break;
            case ConstraintType::INEQUALITY_Y_GT:
                if (!(p.y > constraint.value1)) return false;
                break;
            case ConstraintType::INEQUALITY_Y_LT:
                if (!(p.y < constraint.value1)) return false;
                break;
            default:
                break;
        }
    }
    return true;
}

Point ConstraintManager::correctPoint(const Point& p) const {
    Point result = p;
    
    for (const auto& constraint : constraints) {
        switch (constraint.type) {
            case ConstraintType::INEQUALITY_X_GT:
                if (result.x <= constraint.value1) {
                    result.x = constraint.value1 + params.stepSize;
                }
                break;
            case ConstraintType::INEQUALITY_X_LT:
                if (result.x >= constraint.value1) {
                    result.x = constraint.value1 - params.stepSize;
                }
                break;
            case ConstraintType::INEQUALITY_Y_GT:
                if (result.y <= constraint.value1) {
                    result.y = constraint.value1 + params.stepSize;
                }
                break;
            case ConstraintType::INEQUALITY_Y_LT:
                if (result.y >= constraint.value1) {
                    result.y = constraint.value1 - params.stepSize;
                }
                break;
            default:
                break;
        }
    }
    
    return result;
}

void ConstraintManager::insertFixedPoints(std::vector<Point>& trajectory) const {
    if (!params.useFixedPoints || trajectory.size() < 2) {
        return;
    }
    
    std::vector<Point> fixedPoints = getFixedPoints();
    
    for (const auto& fixedPoint : fixedPoints) {
        // Проверяем, есть ли уже эта точка в траектории
        bool alreadyExists = false;
        for (const auto& point : trajectory) {
            if (std::abs(point.x - fixedPoint.x) < 0.001 &&
                std::abs(point.y - fixedPoint.y) < 0.001) {
                alreadyExists = true;
                break;
            }
        }
        
        if (alreadyExists) {
            continue;
        }
        
        // Находим ближайший сегмент для вставки
        size_t bestIndex = 0;
        double minDistance = std::numeric_limits<double>::max();
        
        for (size_t i = 0; i < trajectory.size() - 1; ++i) {
            const Point& p1 = trajectory[i];
            const Point& p2 = trajectory[i + 1];
            
            // Вычисляем расстояние от точки до отрезка
            double dx = p2.x - p1.x;
            double dy = p2.y - p1.y;
            
            if (dx == 0 && dy == 0) {
                double dist = fixedPoint.distance(p1);
                if (dist < minDistance) {
                    minDistance = dist;
                    bestIndex = i;
                }
                continue;
            }
            
            double t = ((fixedPoint.x - p1.x) * dx + (fixedPoint.y - p1.y) * dy) / 
                      (dx * dx + dy * dy);
            
            t = std::max(0.0, std::min(1.0, t));
            
            double projX = p1.x + t * dx;
            double projY = p1.y + t * dy;
            
            double dist = std::sqrt((fixedPoint.x - projX) * (fixedPoint.x - projX) +
                                   (fixedPoint.y - projY) * (fixedPoint.y - projY));
            
            if (dist < minDistance) {
                minDistance = dist;
                bestIndex = i;
            }
        }
        
        // Вставляем точку после bestIndex
        trajectory.insert(trajectory.begin() + bestIndex + 1, fixedPoint);
    }
}

std::vector<Point> ConstraintManager::getFixedPoints() const {
    std::vector<Point> fixedPoints;
    
    for (const auto& constraint : constraints) {
        if (constraint.type == ConstraintType::FIXED_POINT) {
            fixedPoints.push_back(constraint.point);
        }
    }
    
    return fixedPoints;
}

} // namespace vpk