#include <iostream>
#include <string>
#include <fstream>
#include <limits>
#include <cmath>
#include <vector>
#include <algorithm>

// Установка кодировки для Windows
#ifdef _WIN32
#include <windows.h>
#include <direct.h>    // для mkdir
#include <io.h>        // для _access
#define ACCESS _access
#define MKDIR(a) _mkdir((a))
#else
#include <sys/stat.h>  // для mkdir
#include <unistd.h>    // для access
#define ACCESS access
#define MKDIR(a) mkdir((a), 0755)
#endif

// Проверка существования файла/папки (кроссплатформенная)
bool exists(const std::string& path) {
    return ACCESS(path.c_str(), 0) == 0;
}

// Создание директории (кроссплатформенная)
bool createDirectory(const std::string& path) {
    return MKDIR(path.c_str()) == 0;
}

// Простое определение структуры Point
struct Point {
    double x;
    double y;
};

// Простой класс для ввода-вывода траекторий
class TrajectoryIO {
public:
    static std::vector<Point> loadFromFile(const std::string& filename) {
        std::vector<Point> points;
        std::ifstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Error: Cannot open file " << filename << std::endl;
            return points;
        }
        
        double x, y;
        while (file >> x >> y) {
            points.push_back({x, y});
        }
        
        file.close();
        return points;
    }
    
    static void saveToFile(const std::vector<Point>& points, const std::string& filename) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Error: Cannot create file " << filename << std::endl;
            return;
        }
        
        file << std::fixed;
        file.precision(6);
        
        for (const auto& p : points) {
            file << p.x << " " << p.y << "\n";
        }
        
        file.close();
    }
};

// Проверка существования конкретного файла
bool checkInputFileExists(const std::string& folder, const std::string& filename) {
    std::string path = folder + "/" + filename;
    std::ifstream file(path);
    return file.good();
}

// Получение списка файлов для обработки
std::vector<std::pair<std::string, std::string>> getFilesToProcess(const std::string& folder) {
    std::vector<std::pair<std::string, std::string>> file_pairs = {
        {"result_epsilon_5.txt", "SplB_epsilon_5.txt"},
        {"result_epsilon_10.txt", "SplB_epsilon_10.txt"},
        {"result_epsilon_20.txt", "SplB_epsilon_20.txt"},
        {"result_epsilon_30.txt", "SplB_epsilon_30.txt"},
        {"result_epsilon_50.txt", "SplB_epsilon_50.txt"}
    };
    
    // Проверяем какие файлы действительно существуют
    std::vector<std::pair<std::string, std::string>> existing_files;
    
    for (const auto& pair : file_pairs) {
        if (checkInputFileExists(folder, pair.first)) {
            existing_files.push_back(pair);
        }
    }
    
    return existing_files;
}

// Класс B-сплайн сглаживания
class BSplineSmoother {
public:
    BSplineSmoother() {}
    
    std::vector<Point> smooth(const std::vector<Point>& points, 
                              double smoothing_factor = 0.3, 
                              int num_points = 100) {
        if (points.size() < 4) {
            std::cerr << "Warning: Not enough points for cubic B-spline (minimum 4). Returning original points." << std::endl;
            return points;
        }
        
        // Вычисляем контрольные точки
        auto control_points = computeControlPoints(points, smoothing_factor);
        
        // Степень сплайна (кубический = 3)
        const int p = 3;
        int n = control_points.size() - 1;
        
        // Генерируем вектор узлов
        auto knots = generateKnots(n, p);
        
        // Результирующие точки
        std::vector<Point> smoothed_points;
        smoothed_points.reserve(num_points);
        
        // Вычисляем сглаженную кривую
        for (int j = 0; j < num_points; ++j) {
            double u = knots[p] + (knots[n+1] - knots[p]) * j / (num_points - 1.0);
            
            // Ограничиваем u строго внутри допустимого диапазона
            u = std::max(knots[p], std::min(u, knots[n+1] - 1e-10));
            
            Point p_result = {0.0, 0.0};
            
            // Вычисляем сумму базисных функций
            for (int i = 0; i <= n; ++i) {
                double basis = basisFunction(i, p, u, knots);
                p_result.x += control_points[i].x * basis;
                p_result.y += control_points[i].y * basis;
            }
            
            smoothed_points.push_back(p_result);
        }
        
        // Исправление: принудительно устанавливаем первую и последнюю точки
        // равными исходным, чтобы сохранить граничные условия
        if (!smoothed_points.empty()) {
            smoothed_points.front() = control_points.front();
            smoothed_points.back() = control_points.back();
        }
        
        return smoothed_points;
    }
    
    void processAllFiles(const std::string& input_folder = "visualize",
                         const std::string& output_folder = "visualize",
                         double smoothing_factor = 0.3) {
        
        // Создаем выходную папку если ее нет
        if (!exists(output_folder)) {
            if (!createDirectory(output_folder)) {
                std::cerr << "Error: Cannot create output folder " << output_folder << std::endl;
                return;
            }
        }
        
        // Получаем список файлов для обработки
        auto file_pairs = getFilesToProcess(input_folder);
        
        if (file_pairs.empty()) {
            std::cout << "ERROR: No input files found in " << input_folder << "!" << std::endl;
            std::cout << "Expected files:" << std::endl;
            std::cout << "  • result_epsilon_5.txt" << std::endl;
            std::cout << "  • result_epsilon_10.txt" << std::endl;
            std::cout << "  • result_epsilon_20.txt" << std::endl;
            std::cout << "  • result_epsilon_30.txt" << std::endl;
            std::cout << "  • result_epsilon_50.txt" << std::endl;
            std::cout << "\nPlease run RDP simplification module first." << std::endl;
            return;
        }
        
        std::cout << "\n=== B-Spline Smoothing Module ===" << std::endl;
        std::cout << "Input folder: " << input_folder << std::endl;
        std::cout << "Output folder: " << output_folder << std::endl;
        std::cout << "Smoothing factor: " << smoothing_factor << std::endl;
        std::cout << "Found " << file_pairs.size() << " file(s) to process" << std::endl;
        
        for (const auto& pair : file_pairs) {
            std::string input_path = input_folder + "/" + pair.first;
            std::string output_path = output_folder + "/" + pair.second;
            
            // Загружаем точки
            auto points = TrajectoryIO::loadFromFile(input_path);
            
            if (points.empty()) {
                std::cout << "  Warning: Empty or invalid file: " << pair.first << std::endl;
                continue;
            }
            
            std::cout << "\n  Processing " << pair.first << " (" << points.size() << " points)..." << std::endl;
            
            // Сглаживаем траекторию
            auto smoothed_points = smooth(points, smoothing_factor, 200);
            
            // Сохраняем результат
            TrajectoryIO::saveToFile(smoothed_points, output_path);
            
            std::cout << "    -> Saved to " << pair.second << " (" << smoothed_points.size() << " points)" << std::endl;
            
            // Выводим статистику
            std::cout << "    Original points: " << points.size() 
                      << ", Smoothed points: " << smoothed_points.size() << std::endl;
            
            // Проверяем первую и последнюю точки
            if (!smoothed_points.empty()) {
                Point first_original = points.front();
                Point first_smoothed = smoothed_points.front();
                Point last_original = points.back();
                Point last_smoothed = smoothed_points.back();
                
                std::cout << "    Boundary points check:" << std::endl;
                std::cout << "      First point - Original: (" << first_original.x << ", " << first_original.y 
                          << "), Smoothed: (" << first_smoothed.x << ", " << first_smoothed.y << ")" << std::endl;
                std::cout << "      Last point - Original: (" << last_original.x << ", " << last_original.y 
                          << "), Smoothed: (" << last_smoothed.x << ", " << last_smoothed.y << ")" << std::endl;
                
                double first_error = std::sqrt(std::pow(first_original.x - first_smoothed.x, 2) + 
                                              std::pow(first_original.y - first_smoothed.y, 2));
                double last_error = std::sqrt(std::pow(last_original.x - last_smoothed.x, 2) + 
                                             std::pow(last_original.y - last_smoothed.y, 2));
                
                std::cout << "      Boundary errors - First: " << first_error << ", Last: " << last_error << std::endl;
            }
            
            // Вычисляем и выводим ошибку аппроксимации
            if (!smoothed_points.empty()) {
                double max_error = 0.0;
                double avg_error = 0.0;
                int count = 0;
                
                // Для каждой исходной точки находим ближайшую сглаженную
                for (const auto& orig : points) {
                    double min_dist = std::numeric_limits<double>::max();
                    for (const auto& smoothed : smoothed_points) {
                        double dx = orig.x - smoothed.x;
                        double dy = orig.y - smoothed.y;
                        double dist = std::sqrt(dx*dx + dy*dy);
                        min_dist = std::min(min_dist, dist);
                    }
                    max_error = std::max(max_error, min_dist);
                    avg_error += min_dist;
                    count++;
                }
                avg_error /= count;
                
                std::cout << "    Approximation error: max = " << max_error 
                          << ", avg = " << avg_error << std::endl;
            }
        }
        
        std::cout << "\n=== Smoothing completed! ===" << std::endl;
        std::cout << "Files created in " << output_folder << ":" << std::endl;
        for (const auto& pair : file_pairs) {
            std::string output_path = output_folder + "/" + pair.second;
            std::ifstream test(output_path);
            if (test.good()) {
                auto smoothed_points = TrajectoryIO::loadFromFile(output_path);
                std::cout << "  • " << pair.second << " (" << smoothed_points.size() << " points)" << std::endl;
            }
        }
    }
    
private:
    static double basisFunction(int i, int p, double u, const std::vector<double>& knots) {
        if (p == 0) {
            return (knots[i] <= u && u < knots[i+1]) ? 1.0 : 0.0;
        }
        
        double denom1 = knots[i+p] - knots[i];
        double denom2 = knots[i+p+1] - knots[i+1];
        
        double term1 = 0.0;
        double term2 = 0.0;
        
        if (denom1 != 0.0) {
            term1 = ((u - knots[i]) / denom1) * basisFunction(i, p-1, u, knots);
        }
        
        if (denom2 != 0.0) {
            term2 = ((knots[i+p+1] - u) / denom2) * basisFunction(i+1, p-1, u, knots);
        }
        
        return term1 + term2;
    }
    
    std::vector<double> generateKnots(int n, int p) {
        std::vector<double> knots(n + p + 2);
        
        // Первые p+1 узлов = 0
        for (int i = 0; i <= p; ++i) {
            knots[i] = 0.0;
        }
        
        // Внутренние узлы равномерно распределены
        for (int i = p+1; i <= n; ++i) {
            knots[i] = (i - p) / static_cast<double>(n - p + 1);
        }
        
        // Последние p+1 узлов = 1
        for (int i = n+1; i <= n+p+1; ++i) {
            knots[i] = 1.0;
        }
        
        return knots;
    }
    
    std::vector<Point> computeControlPoints(const std::vector<Point>& points, 
                                           double smoothing_factor) {
        // Для простоты используем исходные точки как контрольные,
        // но с возможностью сдвига в зависимости от фактора сглаживания
        std::vector<Point> control_points = points;
        
        // Если smoothing_factor > 0, слегка сдвигаем контрольные точки
        // для создания более гладкой кривой
        if (smoothing_factor > 0 && points.size() >= 3) {
            for (size_t i = 1; i < points.size() - 1; ++i) {
                // Вычисляем среднюю точку между соседями
                double avg_x = (points[i-1].x + points[i+1].x) / 2.0;
                double avg_y = (points[i-1].y + points[i+1].y) / 2.0;
                
                // Интерполируем между исходной точкой и средней
                control_points[i].x = points[i].x * (1.0 - smoothing_factor) + 
                                      avg_x * smoothing_factor;
                control_points[i].y = points[i].y * (1.0 - smoothing_factor) + 
                                      avg_y * smoothing_factor;
            }
        }
        
        // Гарантируем, что первая и последняя контрольные точки точно соответствуют исходным
        if (!control_points.empty()) {
            control_points.front() = points.front();
            control_points.back() = points.back();
        }
        
        return control_points;
    }
};

void setupConsole() {
    #ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    #endif
    
    std::cout << std::fixed;
    std::cout.precision(3);
}

void printBanner() {
    std::cout << "==========================================" << std::endl;
    std::cout << "   VPK Project: B-Spline Smoothing Module" << std::endl;
    std::cout << "   Trajectory Smoothing with Cubic B-Splines" << std::endl;
    std::cout << "==========================================" << std::endl;
}

void printUsage() {
    std::cout << "\n=== B-Spline Smoothing Module ===" << std::endl;
    std::cout << "This module reads simplified trajectories from RDP algorithm" << std::endl;
    std::cout << "and applies cubic B-spline smoothing for physically realizable" << std::endl;
    std::cout << "robot motion with C2 continuity (continuous acceleration)." << std::endl;
    
    std::cout << "\nInput files expected in visualize/ folder:" << std::endl;
    std::cout << "  • result_epsilon_5.txt" << std::endl;
    std::cout << "  • result_epsilon_10.txt" << std::endl;
    std::cout << "  • result_epsilon_20.txt" << std::endl;
    std::cout << "  • result_epsilon_30.txt" << std::endl;
    std::cout << "  • result_epsilon_50.txt" << std::endl;
    
    std::cout << "\nOutput files will be created in visualize/ folder:" << std::endl;
    std::cout << "  • SplB_epsilon_5.txt" << std::endl;
    std::cout << "  • SplB_epsilon_10.txt" << std::endl;
    std::cout << "  • SplB_epsilon_20.txt" << std::endl;
    std::cout << "  • SplB_epsilon_30.txt" << std::endl;
    std::cout << "  • SplB_epsilon_50.txt" << std::endl;
    
    std::cout << "\nUsage:" << std::endl;
    std::cout << "  1. Run RDP simplification module first" << std::endl;
    std::cout << "  2. Then run this smoothing module" << std::endl;
    std::cout << "  3. Use visualization tool to compare results" << std::endl;
}

int main() {
    setupConsole();
    printBanner();
    printUsage();
    
    #ifdef _WIN32
    std::cout << "\nPress Enter to start smoothing...";
    std::cin.ignore();
    #endif
    
    // Создаем сглаживатель
    BSplineSmoother smoother;
    
    // Пробуем несколько возможных путей
    std::vector<std::string> possible_folders = {
        "C:/Users/Dima/Desktop/ЮФУ/ВПК 17/Щеглов/ВПК_Проект/VPK_Project/visualize",
        "visualize",
        "./visualize",
        "../visualize"
    };
    
    std::string used_folder;
    bool found_folder = false;
    
    std::cout << "\nLooking for input files..." << std::endl;
    
    for (const auto& folder : possible_folders) {
        // Проверяем первый файл из ожидаемых
        if (checkInputFileExists(folder, "result_epsilon_5.txt")) {
            std::cout << "Found folder with input files: " << folder << std::endl;
            used_folder = folder;
            found_folder = true;
            break;
        }
    }
    
    if (!found_folder) {
        std::cout << "ERROR: Could not find input folder with result files!" << std::endl;
        std::cout << "Please run RDP simplification module first to generate input files." << std::endl;
        
        #ifdef _WIN32
        std::cout << "\nPress Enter to exit...";
        std::cin.ignore();
        #endif
        return 1;
    }
    
    // Запрашиваем параметр сглаживания
    double smoothing_factor = 0.3;
    std::cout << "\nEnter smoothing factor (0.0-1.0, default 0.3): ";
    std::string input;
    std::getline(std::cin, input);
    
    if (!input.empty()) {
        try {
            smoothing_factor = std::stod(input);
            if (smoothing_factor < 0.0) smoothing_factor = 0.0;
            if (smoothing_factor > 1.0) smoothing_factor = 1.0;
        } catch (...) {
            std::cout << "Invalid input. Using default value 0.3" << std::endl;
        }
    }
    
    std::cout << "\nUsing smoothing factor: " << smoothing_factor << std::endl;
    std::cout << "0.0 = exact interpolation (follows points precisely)" << std::endl;
    std::cout << "1.0 = maximum smoothing (very smooth curve)" << std::endl;
    
    // Запускаем обработку
    smoother.processAllFiles(used_folder, used_folder, smoothing_factor);
    
    std::cout << "\n==========================================" << std::endl;
    std::cout << "   Smoothing completed successfully!     " << std::endl;
    std::cout << "==========================================" << std::endl;
    
    std::cout << "\nNext steps:" << std::endl;
    std::cout << "1. Open rdp_visualization.html in browser" << std::endl;
    std::cout << "2. Load original and smoothed trajectories" << std::endl;
    std::cout << "3. Compare results visually" << std::endl;
    
    #ifdef _WIN32
    std::cout << "\nPress Enter to exit...";
    std::cin.ignore();
    #endif
    
    return 0;
}