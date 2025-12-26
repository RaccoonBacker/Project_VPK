#include "trajectory_io.h"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <random>

namespace vpk {

std::vector<Point> TrajectoryIO::loadFromFile(const std::string& filename) {
    std::vector<Point> points;
    std::ifstream file(filename);
    
    if (!file.is_open()) {
        std::cerr << "ERROR: Could not open file '" << filename << "'" << std::endl;
        std::cerr << "Make sure the file exists and you have read permissions." << std::endl;
        return points; // возвращаем пустой вектор
    }
    
    std::cout << "DEBUG: Opened file '" << filename << "'" << std::endl;
    
    std::string line;
    int lineNumber = 0;
    int parsedPoints = 0;
    
    while (std::getline(file, line)) {
        lineNumber++;
        
        // Пропускаем пустые строки
        if (line.empty()) continue;
        
        // Убираем начальные и конечные пробелы
        size_t start = line.find_first_not_of(" \t");
        size_t end = line.find_last_not_of(" \t");
        if (start == std::string::npos || end == std::string::npos) continue;
        
        std::string cleanLine = line.substr(start, end - start + 1);
        
        // Игнорируем комментарии (строки начинающиеся с #)
        if (cleanLine[0] == '#') continue;
        
        std::istringstream iss(cleanLine);
        double x, y;
        
        if (iss >> x >> y) {
            points.push_back(Point(x, y));
            parsedPoints++;
        } else {
            std::cerr << "WARNING: Could not parse line " << lineNumber 
                      << ": '" << line << "'" << std::endl;
            std::cerr << "Expected format: X Y (two numbers separated by space)" << std::endl;
        }
        
        // Проверяем на конец файла или ошибки
        if (file.eof()) break;
    }
    
    file.close();
    
    std::cout << "DEBUG: Parsed " << parsedPoints << " points from " 
              << lineNumber << " lines" << std::endl;
    
    if (points.empty()) {
        std::cerr << "WARNING: No valid data points found in file '" << filename << "'" << std::endl;
        std::cerr << "File format should be:" << std::endl;
        std::cerr << "  X1 Y1" << std::endl;
        std::cerr << "  X2 Y2" << std::endl;
        std::cerr << "  ..." << std::endl;
    }
    
    return points;
}

bool TrajectoryIO::saveToFile(const std::vector<Point>& points, 
                              const std::string& filename) {
    std::ofstream file(filename);
    
    if (!file.is_open()) {
        std::cerr << "Error: Could not create file " << filename << std::endl;
        return false;
    }
    
    file << std::fixed << std::setprecision(6);
    for (const auto& p : points) {
        file << p.x << " " << p.y << std::endl;
    }
    
    file.close();
    return true;
}

std::vector<Point> TrajectoryIO::generateTestTrajectory(size_t numPoints) {
    std::vector<Point> trajectory;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> noise(-0.1, 0.1);
    
    for (size_t i = 0; i < numPoints; ++i) {
        double x = static_cast<double>(i);
        double y = std::sin(x * 0.5) + std::cos(x * 0.3) + noise(gen);
        trajectory.push_back(Point(x, y));
    }
    
    return trajectory;
}

void TrajectoryIO::printTrajectory(const std::vector<Point>& points, 
                                   const std::string& title,
                                   size_t maxPointsToShow) {
    if (!title.empty()) {
        std::cout << "\n" << title << ":" << std::endl;
    }
    
    size_t pointsToShow = std::min(points.size(), maxPointsToShow);
    
    for (size_t i = 0; i < pointsToShow; ++i) {
        std::cout << "  " << std::setw(3) << i << ": " 
                  << std::fixed << std::setprecision(3)
                  << "(" << std::setw(6) << points[i].x 
                  << ", " << std::setw(6) << points[i].y << ")" << std::endl;
    }
    
    if (points.size() > maxPointsToShow) {
        std::cout << "  ... and " << (points.size() - maxPointsToShow) 
                  << " more points" << std::endl;
    }
    
    std::cout << "  Total points: " << points.size() << std::endl;
}

double TrajectoryIO::calculateLength(const std::vector<Point>& points) {
    if (points.size() < 2) return 0.0;
    
    double length = 0.0;
    for (size_t i = 1; i < points.size(); ++i) {
        length += points[i].distance(points[i-1]);
    }
    
    return length;
}

void TrajectoryIO::compareTrajectories(const std::vector<Point>& original,
                                       const std::vector<Point>& simplified,
                                       const std::string& testName) {
    if (original.empty() || simplified.empty()) {
        std::cout << "Error: Empty trajectory in comparison" << std::endl;
        return;
    }
    
    double originalLength = calculateLength(original);
    double simplifiedLength = calculateLength(simplified);
    
    std::cout << "\n" << testName << ":" << std::endl;
    std::cout << "  Original points: " << original.size() 
              << ", Length: " << std::fixed << std::setprecision(3) 
              << originalLength << std::endl;
    std::cout << "  Simplified points: " << simplified.size() 
              << ", Length: " << simplifiedLength << std::endl;
    std::cout << "  Compression: " 
              << std::setprecision(1) 
              << (100.0 * (original.size() - simplified.size()) / original.size())
              << "%" << std::endl;
    std::cout << "  Length change: " 
              << std::setprecision(2) 
              << (100.0 * (simplifiedLength - originalLength) / originalLength)
              << "%" << std::endl;
}

} // namespace vpk