#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <memory>

#ifdef _WIN32
#include <windows.h>
#include <direct.h>
#define MKDIR(a) _mkdir((a))
#else
#include <sys/stat.h>
#define MKDIR(a) mkdir((a), 0755)
#endif

#include "point.h"
#include "trajectory_io.h"
#include "rdp_simplifier.h"
#include "bspline_smoother.h"
#include "constraints.h"
#include "rdp_simplifier_constrained.h"
#include "bspline_smoother_constrained.h"

using namespace vpk;

// Функция для настройки консоли под русский язык (Windows)
void setupConsole() {
    #ifdef _WIN32
    // Устанавливаем кодировку UTF-8 и русскую локаль
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
    #endif
    
    std::cout << std::fixed << std::setprecision(3);
    std::srand(std::time(0));
}

void printBanner() {
    std::cout << "=================================================" << std::endl;
    std::cout << "   VPK Project: Обработчик траекторий            " << std::endl;
    std::cout << "   Упрощение Раммера-Дугласа-Пекера + B-сплайны  " << std::endl;
    std::cout << "   с поддержкой ограничений                     " << std::endl;
    std::cout << "=================================================" << std::endl;
}

void printMenu() {
    std::cout << "\n=== Главное меню ===" << std::endl;
    std::cout << "1. Сгенерировать или загрузить точки траектории" << std::endl;
    std::cout << "2. Определить ограничения (опционально)" << std::endl;
    std::cout << "3. Выполнить RDP-упрощение с ограничениями" << std::endl;
    std::cout << "4. Выполнить B-сплайн сглаживание с ограничениями" << std::endl;
    std::cout << "5. Пакетная обработка всех файлов" << std::endl;
    std::cout << "6. Сохранить текущие ограничения в файл" << std::endl;
    std::cout << "7. Просмотр результатов" << std::endl;
    std::cout << "8. Выход" << std::endl;
}

void explainInequalityTypes() {
    std::cout << "\n=== Типы неравенств (для ограничений) ===" << std::endl;
    std::cout << "• X_GT - X больше значения (X > значение)" << std::endl;
    std::cout << "   Пример: X_GT 2.0 означает X > 2.0" << std::endl;
    std::cout << "   Точки будут отодвинуты на минимальный шаг от 2.0" << std::endl;
    
    std::cout << "\n• X_LT - X меньше значения (X < значение)" << std::endl;
    std::cout << "   Пример: X_LT 10.0 означает X < 10.0" << std::endl;
    std::cout << "   Точки будут отодвинуты на минимальный шаг от 10.0" << std::endl;
    
    std::cout << "\n• Y_GT - Y больше значения (Y > значение)" << std::endl;
    std::cout << "   Пример: Y_GT 1.5 означает Y > 1.5" << std::endl;
    std::cout << "   Точки будут отодвинуты на минимальный шаг от 1.5" << std::endl;
    
    std::cout << "\n• Y_LT - Y меньше значения (Y < значение)" << std::endl;
    std::cout << "   Пример: Y_LT 5.0 означает Y < 5.0" << std::endl;
    std::cout << "   Точки будут отодвинуты на минимальный шаг от 5.0" << std::endl;
    
    std::cout << "\n=== Примеры использования ===" << std::endl;
    std::cout << "• Чтобы запретить области слева: X_GT 2.0" << std::endl;
    std::cout << "• Чтобы запретить области справа: X_LT 8.0" << std::endl;
    std::cout << "• Чтобы запретить области снизу: Y_GT 1.0" << std::endl;
    std::cout << "• Чтобы запретить области сверху: Y_LT 4.0" << std::endl;
}

std::vector<Point> getTrajectoryFromUser() {
    std::cout << "\n=== Загрузка/генерация траектории ===" << std::endl;
    std::cout << "1. Сгенерировать горный ландшафт (100 точек)" << std::endl;
    std::cout << "2. Сгенерировать ЭКГ-сигнал (100 точек)" << std::endl;
    std::cout << "3. Сгенерировать случайную траекторию (100 точек)" << std::endl;
    std::cout << "4. Загрузить из файла" << std::endl;
    std::cout << "5. Использовать простые тестовые данные (15 точек)" << std::endl;
    
    int choice;
    std::cout << "\nВыберите опцию (1-5): ";
    std::cin >> choice;
    
    std::vector<Point> trajectory;
    
    switch (choice) {
        case 1: {
            // Горный ландшафт
            for (int i = 0; i < 100; i++) {
                double x = i * 0.5;
                double y = 3.0 + 2.0 * sin(x * 0.2) + sin(x * 0.5);
                trajectory.push_back(Point(x, y));
            }
            std::cout << "Сгенерирован горный ландшафт из 100 точек" << std::endl;
            break;
        }
        case 2: {
            // ЭКГ-сигнал
            for (int i = 0; i < 100; i++) {
                double x = i * 0.5;
                double y = 0.0;
                
                y += (std::rand() % 100) / 500.0 - 0.1;
                
                if (i % 20 == 5) y += 2.0;  // R пик
                if (i % 20 == 4) y += 0.5;  // Q
                if (i % 20 == 6) y += 0.7;  // S
                if (i % 20 == 2) y += 0.3;  // P волна
                if (i % 20 == 8) y += 0.4;  // T волна
                
                trajectory.push_back(Point(x, y));
            }
            std::cout << "Сгенерирован ЭКГ-сигнал из 100 точек" << std::endl;
            break;
        }
        case 3: {
            // Случайная траектория
            for (int i = 0; i < 100; i++) {
                double x = i * 0.5;
                double y = sin(x * 0.5) + cos(x * 0.3) + ((std::rand() % 100) / 100.0 - 0.5) * 0.2;
                trajectory.push_back(Point(x, y));
            }
            std::cout << "Сгенерирована случайная траектория из 100 точек" << std::endl;
            break;
        }
        case 4: {
            std::string filename;
            std::cout << "Введите имя файла: ";
            std::cin >> filename;
            
            trajectory = TrajectoryIO::loadFromFile(filename);
            if (trajectory.empty()) {
                std::cout << "Не удалось загрузить файл. Использую тестовые данные." << std::endl;
                trajectory = getTrajectoryFromUser(); // Рекурсивный вызов
            } else {
                std::cout << "Загружено " << trajectory.size() << " точек из файла " << filename << std::endl;
            }
            break;
        }
        case 5: {
            // Простые тестовые данные
            trajectory = {
                {0.0, 0.0}, {1.0, 0.5}, {2.0, 0.0}, {3.0, 1.0}, {4.0, 0.0},
                {5.0, 0.5}, {6.0, 0.0}, {7.0, 0.8}, {8.0, 0.0}, {9.0, 0.3},
                {10.0, 0.0}, {11.0, 1.2}, {12.0, 0.0}, {13.0, 0.4}, {14.0, 0.0}
            };
            std::cout << "Используются простые тестовые данные (15 точек)" << std::endl;
            break;
        }
        default:
            std::cout << "Неверный выбор. Использую горный ландшафт." << std::endl;
            trajectory = getTrajectoryFromUser();
    }
    
    // Показываем первые 5 точек для проверки
    std::cout << "\nПервые 5 точек:" << std::endl;
    for (size_t i = 0; i < std::min(trajectory.size(), size_t(5)); ++i) {
        std::cout << "  Точка " << i << ": (" << trajectory[i].x 
                  << ", " << trajectory[i].y << ")" << std::endl;
    }
    
    return trajectory;
}

void defineConstraints(ConstraintManager& constraintManager) {
    std::cout << "\n=== Определение ограничений ===" << std::endl;
    std::cout << "Ограничения позволяют задать:" << std::endl;
    std::cout << "1. Фиксированные точки (которые нельзя двигать)" << std::endl;
    std::cout << "2. Запрещенные области (неравенства)" << std::endl;
    
    char showExplanation;
    std::cout << "\nПоказать объяснение типов неравенств? (д/н): ";
    std::cin >> showExplanation;
    
    if (showExplanation == 'д' || showExplanation == 'Д' || showExplanation == 'y' || showExplanation == 'Y') {
        explainInequalityTypes();
    }
    
    constraintManager.clear();
    ConstraintParams params;
    
    char useFixedPoints;
    std::cout << "\nХотите задать фиксированные точки? (д/н): ";
    std::cin >> useFixedPoints;
    
    if (useFixedPoints == 'д' || useFixedPoints == 'Д' || useFixedPoints == 'y' || useFixedPoints == 'Y') {
        params.useFixedPoints = true;
        
        int numPoints;
        std::cout << "Сколько фиксированных точек задать? ";
        std::cin >> numPoints;
        
        for (int i = 0; i < numPoints; i++) {
            std::cout << "\nФиксированная точка #" << (i + 1) << ":" << std::endl;
            double x, y;
            std::cout << "  Координата X: ";
            std::cin >> x;
            std::cout << "  Координата Y: ";
            std::cin >> y;
            
            constraintManager.addConstraint(Constraint(ConstraintType::FIXED_POINT, Point(x, y)));
            std::cout << "  Добавлена фиксированная точка в (" << x << ", " << y << ")" << std::endl;
            
            // Объяснение
            std::cout << "  Примечание: Эта точка останется неподвижной при упрощении" << std::endl;
            std::cout << "  и будет использована как опорная при сглаживании" << std::endl;
        }
    }
    
    char useInequalities;
    std::cout << "\nХотите задать ограничения-неравенства? (д/н): ";
    std::cin >> useInequalities;
    
    if (useInequalities == 'д' || useInequalities == 'Д' || useInequalities == 'y' || useInequalities == 'Y') {
        params.useInequalities = true;
        
        // Запрос шага отступа
        std::cout << "\nВыберите шаг минимального отступа:" << std::endl;
        std::cout << "1. Целые числа (шаг 1.0)" << std::endl;
        std::cout << "   Пример: если X > 2, то X станет 3.0" << std::endl;
        std::cout << "2. Десятичные (шаг 0.1)" << std::endl;
        std::cout << "   Пример: если X > 2, то X станет 2.1" << std::endl;
        std::cout << "3. Сотые (шаг 0.01) - рекомендуется" << std::endl;
        std::cout << "   Пример: если X > 2, то X станет 2.01" << std::endl;
        
        int stepChoice;
        std::cout << "Выбор (1-3): ";
        std::cin >> stepChoice;
        
        switch (stepChoice) {
            case 1: 
                params.stepSize = 1.0; 
                std::cout << "Установлен шаг: целые числа (1.0)" << std::endl;
                break;
            case 2: 
                params.stepSize = 0.1; 
                std::cout << "Установлен шаг: десятичные (0.1)" << std::endl;
                break;
            case 3: 
                params.stepSize = 0.01; 
                std::cout << "Установлен шаг: сотые (0.01)" << std::endl;
                break;
            default: 
                params.stepSize = 0.01;
                std::cout << "Установлен шаг по умолчанию: сотые (0.01)" << std::endl;
        }
        
        int numIneq;
        std::cout << "\nСколько неравенств задать? ";
        std::cin >> numIneq;
        
        for (int i = 0; i < numIneq; i++) {
            std::cout << "\nНеравенство #" << (i + 1) << ":" << std::endl;
            std::cout << "Доступные типы: X_GT, X_LT, Y_GT, Y_LT" << std::endl;
            std::string type;
            std::cout << "Тип неравенства: ";
            std::cin >> type;
            
            double value;
            std::cout << "Значение: ";
            std::cin >> value;
            
            // Перевод на русский для пользователя
            std::string russianType;
            if (type == "X_GT") {
                constraintManager.addConstraint(Constraint(ConstraintType::INEQUALITY_X_GT, value));
                russianType = "X > " + std::to_string(value);
                std::cout << "  Добавлено: X больше " << value << std::endl;
                std::cout << "  Смысл: запрещена область, где X <= " << value << std::endl;
            }
            else if (type == "X_LT") {
                constraintManager.addConstraint(Constraint(ConstraintType::INEQUALITY_X_LT, value));
                russianType = "X < " + std::to_string(value);
                std::cout << "  Добавлено: X меньше " << value << std::endl;
                std::cout << "  Смысл: запрещена область, где X >= " << value << std::endl;
            }
            else if (type == "Y_GT") {
                constraintManager.addConstraint(Constraint(ConstraintType::INEQUALITY_Y_GT, value));
                russianType = "Y > " + std::to_string(value);
                std::cout << "  Добавлено: Y больше " << value << std::endl;
                std::cout << "  Смысл: запрещена область, где Y <= " << value << std::endl;
            }
            else if (type == "Y_LT") {
                constraintManager.addConstraint(Constraint(ConstraintType::INEQUALITY_Y_LT, value));
                russianType = "Y < " + std::to_string(value);
                std::cout << "  Добавлено: Y меньше " << value << std::endl;
                std::cout << "  Смысл: запрещена область, где Y >= " << value << std::endl;
            }
            else {
                std::cout << "  Неизвестный тип. Пропускаем." << std::endl;
                continue;
            }
            
            std::cout << "  Пример коррекции: если точка имеет X=" << (value - 0.5) 
                      << ", она будет изменена на X=" << (value + params.stepSize) << std::endl;
        }
    }
    
    constraintManager.setParams(params);
    
    // Предлагаем загрузить из файла
    char loadFromFile;
    std::cout << "\nЗагрузить ограничения из файла? (д/н): ";
    std::cin >> loadFromFile;
    
    if (loadFromFile == 'д' || loadFromFile == 'Д' || loadFromFile == 'y' || loadFromFile == 'Y') {
        std::string filename;
        std::cout << "Введите имя файла: ";
        std::cin >> filename;
        
        if (constraintManager.loadFromFile(filename)) {
            std::cout << "Ограничения загружены из файла " << filename << std::endl;
        } else {
            std::cout << "Не удалось загрузить ограничения из файла." << std::endl;
        }
    }
    
    // Предлагаем сохранить в файл
    char saveToFile;
    std::cout << "\nСохранить ограничения в файл? (д/н): ";
    std::cin >> saveToFile;
    
    if (saveToFile == 'д' || saveToFile == 'Д' || saveToFile == 'y' || saveToFile == 'Y') {
        std::string filename;
        std::cout << "Введите имя файла: ";
        std::cin >> filename;
        
        if (constraintManager.saveToFile(filename)) {
            std::cout << "Ограничения сохранены в файл " << filename << std::endl;
        } else {
            std::cout << "Не удалось сохранить ограничения." << std::endl;
        }
    }
    
    // Показываем сводку
    std::cout << "\n=== Сводка ограничений ===" << std::endl;
    auto fixedPoints = constraintManager.getFixedPoints();
    std::cout << "Фиксированных точек: " << fixedPoints.size() << std::endl;
    for (size_t i = 0; i < fixedPoints.size(); ++i) {
        std::cout << "  " << (i+1) << ". (" << fixedPoints[i].x 
                  << ", " << fixedPoints[i].y << ")" << std::endl;
    }
    
    std::cout << "Шаг отступа: " << params.stepSize << std::endl;
    if (params.useInequalities) {
        std::cout << "Есть ограничения-неравенства" << std::endl;
    }
    
    if (!params.useFixedPoints && !params.useInequalities) {
        std::cout << "Ограничения не заданы. Алгоритмы будут работать без ограничений." << std::endl;
    }
}

void runRDPWithConstraints(const std::vector<Point>& trajectory, 
                          ConstraintManager& constraintManager) {
    std::cout << "\n=== RDP-упрощение с ограничениями ===" << std::endl;
    std::cout << "Алгоритм Раммера-Дугласа-Пекера с сохранением фиксированных точек" << std::endl;
    
    if (trajectory.empty()) {
        std::cout << "Ошибка: нет точек для обработки." << std::endl;
        return;
    }
    
    // Применяем ограничения к исходной траектории
    std::vector<Point> constrainedTrajectory = trajectory;
    
    std::cout << "1. Добавление фиксированных точек в траекторию..." << std::endl;
    constraintManager.insertFixedPoints(constrainedTrajectory);
    
    std::cout << "2. Применение ограничений-неравенств..." << std::endl;
    constraintManager.applyConstraints(constrainedTrajectory);
    
    std::cout << "Исходных точек: " << trajectory.size() << std::endl;
    std::cout << "После применения ограничений: " << constrainedTrajectory.size() << std::endl;
    
    // Создаем упроститель с поддержкой ограничений
    RDPSimplifierConstrained simplifier;
    simplifier.setConstraintManager(&constraintManager);
    
    // Запрашиваем параметр epsilon
    double epsilon;
    std::cout << "\nВведите значение epsilon (рекомендуется 0.1-0.5): ";
    std::cin >> epsilon;
    
    std::cout << "Epsilon = " << epsilon << " (чем больше, тем сильнее упрощение)" << std::endl;
    
    // Выполняем упрощение
    std::cout << "\n3. Выполнение RDP-упрощения..." << std::endl;
    auto simplified = simplifier.simplify(constrainedTrajectory, epsilon);
    
    // Сохраняем результаты
    MKDIR("results");
    
    TrajectoryIO::saveToFile(trajectory, "results/original.txt");
    TrajectoryIO::saveToFile(constrainedTrajectory, "results/constrained.txt");
    TrajectoryIO::saveToFile(simplified, "results/simplified.txt");
    
    // Выводим статистику
    auto stats = simplifier.getStats(constrainedTrajectory, simplified, epsilon);
    
    std::cout << "\n=== Результаты упрощения ===" << std::endl;
    std::cout << "Исходные точки: " << stats.originalPoints << std::endl;
    std::cout << "После упрощения: " << stats.simplifiedPoints << std::endl;
    std::cout << "Сжатие: " << stats.compressionRatio << "%" << std::endl;
    std::cout << "Изменение длины: " << stats.lengthChange << "%" << std::endl;
    std::cout << "Использованный epsilon: " << stats.epsilonUsed << std::endl;
    std::cout << "Сохранено фиксированных точек: " << stats.fixedPointsPreserved << std::endl;
    
    std::cout << "\nФайлы сохранены в папке results/:" << std::endl;
    std::cout << "• original.txt - исходная траектория" << std::endl;
    std::cout << "• constrained.txt - с примененными ограничениями" << std::endl;
    std::cout << "• simplified.txt - упрощенная траектория" << std::endl;
    
    std::cout << "\nГотово для следующего шага: B-сплайн сглаживание." << std::endl;
}

void runSmoothingWithConstraints(const std::vector<Point>& trajectory,
                                ConstraintManager& constraintManager) {
    std::cout << "\n=== B-сплайн сглаживание с ограничениями ===" << std::endl;
    std::cout << "Кубические B-сплайны с учетом фиксированных точек и ограничений" << std::endl;
    
    // Загружаем упрощенную траекторию или используем текущую
    std::string filename;
    std::cout << "Введите имя файла для сглаживания (или Enter для текущей траектории): ";
    std::cin.ignore();
    std::getline(std::cin, filename);
    
    std::vector<Point> pointsToSmooth;
    
    if (filename.empty()) {
        pointsToSmooth = trajectory;
        std::cout << "Используется текущая траектория (" << pointsToSmooth.size() << " точек)" << std::endl;
    } else {
        pointsToSmooth = TrajectoryIO::loadFromFile(filename);
        if (pointsToSmooth.empty()) {
            std::cout << "Не удалось загрузить файл. Использую текущую траекторию." << std::endl;
            pointsToSmooth = trajectory;
        } else {
            std::cout << "Загружено " << pointsToSmooth.size() << " точек из файла " << filename << std::endl;
        }
    }
    
    // Запрашиваем параметры сглаживания
    double smoothing_factor;
    std::cout << "\nВведите коэффициент сглаживания (0.0-1.0, по умолчанию 0.3): ";
    std::string input;
    std::getline(std::cin, input);
    
    if (input.empty()) {
        smoothing_factor = 0.3;
    } else {
        smoothing_factor = std::stod(input);
        smoothing_factor = std::max(0.0, std::min(1.0, smoothing_factor));
    }
    
    std::cout << "Коэффициент сглаживания: " << smoothing_factor << std::endl;
    std::cout << "0.0 = точная интерполяция (точно по точкам)" << std::endl;
    std::cout << "1.0 = максимальное сглаживание (очень гладкая кривая)" << std::endl;
    
    int num_points;
    std::cout << "Количество точек в выходной траектории (по умолчанию 100): ";
    std::getline(std::cin, input);
    
    if (input.empty()) {
        num_points = 100;
    } else {
        num_points = std::stoi(input);
    }
    
    // Создаем сглаживатель с поддержкой ограничений
    BSplineSmootherConstrained smoother;
    smoother.setConstraintManager(&constraintManager);
    
    // Выполняем сглаживание
    std::cout << "\nВыполнение B-сплайн сглаживания..." << std::endl;
    auto smoothed = smoother.smooth(pointsToSmooth, smoothing_factor, num_points);
    
    // Сохраняем результат
    std::string output_filename;
    std::cout << "Введите имя выходного файла (по умолчанию: smoothed.txt): ";
    std::getline(std::cin, output_filename);
    
    if (output_filename.empty()) {
        output_filename = "smoothed.txt";
    }
    
    if (TrajectoryIO::saveToFile(smoothed, output_filename)) {
        std::cout << "\nСглаженная траектория сохранена в файл " << output_filename << std::endl;
        std::cout << "Количество точек: " << smoothed.size() << std::endl;
        
        // Показываем первые и последние точки
        if (!smoothed.empty()) {
            std::cout << "\nПервая точка: (" << smoothed.front().x 
                      << ", " << smoothed.front().y << ")" << std::endl;
            std::cout << "Последняя точка: (" << smoothed.back().x 
                      << ", " << smoothed.back().y << ")" << std::endl;
        }
    } else {
        std::cout << "Ошибка: не удалось сохранить сглаженную траекторию." << std::endl;
    }
    
    std::cout << "\nСглаживание завершено успешно!" << std::endl;
}

void processAllFilesBatch(const std::vector<Point>& trajectory, 
                         ConstraintManager& constraintManager) {
    std::cout << "\n=== Пакетная обработка файлов ===" << std::endl;
    std::cout << "Обработка всех epsilon-файлов для сравнения результатов" << std::endl;
    
    // Создаем папки если их нет
    MKDIR("visualize");
    MKDIR("results");
    
    // Проверяем, есть ли исходная траектория
    if (trajectory.empty()) {
        std::cout << "Ошибка: исходная траектория не загружена." << std::endl;
        std::cout << "Сначала загрузите или сгенерируйте траекторию (опция 1)." << std::endl;
        return;
    }
    
    // Сохраняем исходную траекторию в visualize/
    TrajectoryIO::saveToFile(trajectory, "visualize/original_trajectory.txt");
    std::cout << "Исходная траектория сохранена в visualize/original_trajectory.txt" << std::endl;
    
    // Сохраняем ограничения в visualize/
    constraintManager.saveToFile("visualize/constraints.txt");
    std::cout << "Ограничения сохранены в visualize/constraints.txt" << std::endl;
    
    // Сохраняем траекторию с примененными ограничениями
    std::vector<Point> constrainedTrajectory = trajectory;
    constraintManager.insertFixedPoints(constrainedTrajectory);
    constraintManager.applyConstraints(constrainedTrajectory);
    TrajectoryIO::saveToFile(constrainedTrajectory, "visualize/constrained_trajectory.txt");
    std::cout << "Траектория с ограничениями сохранена в visualize/constrained_trajectory.txt" << std::endl;
    
    // Используем оригинальные классы для совместимости
    RDPSimplifier simplifier;
    BSplineSmoother smoother;
    
    // Запускаем RDP для разных epsilon
    std::cout << "\n1. Запуск RDP-упрощения для разных epsilon..." << std::endl;
    
    std::vector<double> epsilons = {0.05, 0.10, 0.20, 0.30, 0.50};
    
    for (double epsilon : epsilons) {
        // Используем траекторию с ограничениями
        std::vector<Point> currentTrajectory = constrainedTrajectory;
        
        // Упрощаем
        auto simplified = simplifier.simplify(currentTrajectory, epsilon);
        
        // Сохраняем
        std::string filename = "visualize/result_epsilon_" + 
                              std::to_string(static_cast<int>(epsilon * 100)) + ".txt";
        TrajectoryIO::saveToFile(simplified, filename);
        
        std::cout << "  ε=" << epsilon << ": " << currentTrajectory.size() 
                  << " -> " << simplified.size() << " точек" << std::endl;
    }
    
    // Запускаем B-сплайн сглаживание
    std::cout << "\n2. Запуск B-сплайн сглаживания..." << std::endl;
    smoother.processAllFiles("visualize", "visualize", 0.3);
    
    std::cout << "\n=== Пакетная обработка завершена! ===" << std::endl;
    std::cout << "Результаты сохранены в папке visualize/:" << std::endl;
    std::cout << "• original_trajectory.txt - исходная траектория" << std::endl;
    std::cout << "• constraints.txt - ваши ограничения" << std::endl;
    std::cout << "• constrained_trajectory.txt - траектория с примененными ограничениями" << std::endl;
    std::cout << "• result_epsilon_5.txt - упрощено с ε=0.05" << std::endl;
    std::cout << "• result_epsilon_10.txt - упрощено с ε=0.10" << std::endl;
    std::cout << "• result_epsilon_20.txt - упрощено с ε=0.20" << std::endl;
    std::cout << "• result_epsilon_30.txt - упрощено с ε=0.30" << std::endl;
    std::cout << "• result_epsilon_50.txt - упрощено с ε=0.50" << std::endl;
    std::cout << "• SplB_epsilon_5.txt - сглажено (ε=0.05)" << std::endl;
    std::cout << "• SplB_epsilon_10.txt - сглажено (ε=0.10)" << std::endl;
    std::cout << "• SplB_epsilon_20.txt - сглажено (ε=0.20)" << std::endl;
    std::cout << "• SplB_epsilon_30.txt - сглажено (ε=0.30)" << std::endl;
    std::cout << "• SplB_epsilon_50.txt - сглажено (ε=0.50)" << std::endl;
    
    std::cout << "\nТеперь можно использовать визуализатор для сравнения." << std::endl;
}

void visualizeResults() {
    std::cout << "\n=== Просмотр результатов ===" << std::endl;
    std::cout << "Инструкции по визуализации:" << std::endl;
    std::cout << "1. Откройте папку visualize/" << std::endl;
    std::cout << "2. Используйте HTML-визуализатор (если есть)" << std::endl;
    std::cout << "3. Загрузите сгенерированные файлы:" << std::endl;
    std::cout << "   • results/original.txt - исходная траектория" << std::endl;
    std::cout << "   • results/constrained.txt - с ограничениями" << std::endl;
    std::cout << "   • results/simplified.txt - упрощенная" << std::endl;
    std::cout << "   • visualize/result_epsilon_*.txt - разные уровни упрощения" << std::endl;
    std::cout << "   • visualize/SplB_epsilon_*.txt - разные уровни сглаживания" << std::endl;
    
    // Показываем информацию о файлах
    std::cout << "\nДоступные файлы в папке results/:" << std::endl;
    std::vector<std::string> result_files = {
        "original.txt", "constrained.txt", "simplified.txt"
    };
    
    for (const auto& file : result_files) {
        std::ifstream test("results/" + file);
        if (test.good()) {
            auto points = TrajectoryIO::loadFromFile("results/" + file);
            std::cout << "  • " << file << " (" << points.size() << " точек)" << std::endl;
        }
    }
    
    #ifdef _WIN32
    std::cout << "\nОткрыть папку visualize? (д/н): ";
    char choice;
    std::cin >> choice;
    if (choice == 'д' || choice == 'Д' || choice == 'y' || choice == 'Y') {
        system("start visualize");
    }
    #endif
}

int main() {
    setupConsole();
    printBanner();
    
    // Основные данные
    std::vector<Point> trajectory;
    std::shared_ptr<ConstraintManager> constraintManager = std::make_shared<ConstraintManager>();
    
    // Главный цикл программы
    while (true) {
        printMenu();
        
        int choice;
        std::cout << "\nВыберите опцию (1-8): ";
        std::cin >> choice;
        
        switch (choice) {
            case 1: {
                trajectory = getTrajectoryFromUser();
                // Сохраняем оригинальную траекторию
                MKDIR("results");
                TrajectoryIO::saveToFile(trajectory, "results/original.txt");
                std::cout << "Исходная траектория сохранена в results/original.txt" << std::endl;
                break;
            }
            
            case 2: {
                defineConstraints(*constraintManager);
                break;
            }
            
            case 3: {
                if (trajectory.empty()) {
                    std::cout << "Ошибка: траектория не загружена. Сначала выберите опцию 1." << std::endl;
                } else {
                    runRDPWithConstraints(trajectory, *constraintManager);
                }
                break;
            }
            
            case 4: {
                                if (trajectory.empty()) {
                    std::cout << "Ошибка: траектория не загружена. Сначала выберите опцию 1." << std::endl;
                } else {
                    runSmoothingWithConstraints(trajectory, *constraintManager);
                }
                break;
            }
            
            case 5: {
                if (trajectory.empty()) {
                    std::cout << "Ошибка: траектория не загружена. Сначала выберите опцию 1." << std::endl;
                } else {
                    processAllFilesBatch(trajectory, *constraintManager);
                }
                break;
            }
            
            case 6: {
                std::string filename;
                std::cout << "Введите имя файла для сохранения ограничений: ";
                std::cin >> filename;
                
                if (constraintManager->saveToFile(filename)) {
                    std::cout << "Ограничения сохранены в файл " << filename << std::endl;
                } else {
                    std::cout << "Ошибка: не удалось сохранить ограничения." << std::endl;
                }
                break;
            }
            
            case 7: {
                visualizeResults();
                break;
            }
            
            case 8: {
                std::cout << "\nСпасибо за использование VPK Обработчика траекторий!" << std::endl;
                std::cout << "Выход..." << std::endl;
                return 0;
            }
            
            default:
                std::cout << "Неверная опция. Пожалуйста, выберите от 1 до 8." << std::endl;
        }
        
        #ifdef _WIN32
        std::cout << "\nНажмите Enter для продолжения...";
        std::cin.ignore();
        std::cin.get();
        #endif
    }
    
    return 0;
}