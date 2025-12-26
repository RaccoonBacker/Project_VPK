#pragma once
#include <iostream>
#include <iomanip>
#include <cmath>

namespace vpk {

struct Point {
    double x, y;
    
    Point(double x = 0.0, double y = 0.0) : x(x), y(y) {}
    
    double distance(const Point& other) const {
        double dx = x - other.x;
        double dy = y - other.y;
        return std::sqrt(dx * dx + dy * dy);
    }
    
    void print() const {
        std::cout << std::fixed << std::setprecision(2) 
                  << "(" << x << ", " << y << ")";
    }
    
    // Для записи в файл
    friend std::ostream& operator<<(std::ostream& os, const Point& p) {
        os << p.x << " " << p.y;
        return os;
    }
    
    // Для чтения из файла
    friend std::istream& operator>>(std::istream& is, Point& p) {
        is >> p.x >> p.y;
        return is;
    }
};

} // namespace vpk