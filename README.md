# Замеры различных методов поиска коллизий

## Сравнение на 1-100000 сферах

![image](random-workload-timing.png)

Пунктирная линия - смена конфигурации: 
```
struct SceneConfig {
  float sphere_radius = 0.5f;
  float half_extent = 7.5f;
  std::uint32_t seed = 42;
};
```

была заменена на
```
struct SceneConfig {
  float sphere_radius = 0.5f;
  float half_extent = 10.0f;
  std::uint32_t seed = 42;
};
```

Чтобы немного снизить hit rate при большом количестве сфер

## Сравнение на 1-1000 сферах, линейная шкала времени

![image](random-workload-timing-linear.png)