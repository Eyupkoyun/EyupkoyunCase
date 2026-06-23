# Unitree Go2 Otonom Navigasyon ve Engel Kaçınma (Codeep Teknik Case)

Bu proje, Codeep Teknik Case çalışması kapsamında Unitree Go2 dört ayaklı robotunun simülasyon ortamında yönlendirilmesi, waypoint takibi yapması ve önüne çıkan engellerden otonom olarak kaçınarak hedefe ulaşmasını sağlamak amacıyla geliştirilmiştir.
Demo Vİdeosu: https://youtu.be/i6edb6zwYQs
## 1. Kullanılan Teknolojiler ve Modeller
- **Simülasyon Ortamı:** Gazebo Classic (ROS2 Humble uyumlu)
- **Robot Modeli:** Unitree Go2
- **İşletim Sistemi:** Ubuntu 22.04 / ROS2 Humble
- **Programlama Dili:** Python (rclpy)

## 2. Kurulum Adımları
Çalışma alanınızı oluşturun ve bağımlılıkları yükleyin:

```bash
# Workspace oluşturma ve klonlama
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# Lütfen GitHub reponuzu klonlayın:
git clone https://github.com/Eyupkoyun/EyupkoyunCase.git

# Bağımlılıkların derlenmesi
cd ~/ros2_ws
colcon build --packages-select go2_config go2_navigation
source install/setup.bash
```

## 3. Çalıştırma Adımları
Proje, tek bir çalıştırma komutu ile art arda hem **Waypoint Takibi** hem de **Engel Kaçınma** senaryolarını gerçekleştirecek şekilde tasarlanmıştır.

**Terminal 1 (Gazebo Simülasyonunu Başlatma):**
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch go2_config gazebo.launch.py
```

**Terminal 2 (Otonom Navigasyon Demosunu Başlatma):**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run go2_navigation demo_sequence
```

## 4. Robot Kontrol ve Yönlendirme Yaklaşımı
Robotun otonom hareketi `go2_navigation` paketi altındaki Python düğümleri (node) aracılığıyla sağlanmaktadır.

- **Hareket Kontrolü:** Robota `/cmd_vel` topic'i üzerinden `geometry_msgs/Twist` mesajları gönderilmektedir. Doğrusal (linear) ve açısal (angular) hızlar, hedefe olan uzaklık ve açı farkına bağlı olarak bir **Oransal Kontrolcü (P-Controller)** ile hesaplanır.
- **Hedef Yönlendirme Mantığı:** Robot, mevcut konumu (`x, y, yaw`) ile hedef konum arasındaki Öklid mesafesini ve açı farkını hesaplar. Önce hedefe doğru rotasyon yapar, ardından hem dönerek hem de ilerleyerek hedefe yaklaşır. Hata payı `distance_tolerance` parametresinin altına düştüğünde hedefe ulaşılmış kabul edilir.
- **Waypoint Makinesi:** Hedef dizileri (örn. kare çizme) bir liste olarak tutulur ve bir hedefe ulaşıldığında otomatik olarak listedeki diğer hedefe geçilir (`SQUARE_NAV` aşaması).

## 5. Engel Algılama ve Kaçınma Yaklaşımı
Engel algılama, robotun LiDAR sensöründen (`/scan`) gelen verilerin işlenmesiyle reaktif olarak sağlanır.

- **Sensör İşleme:** Robotun ön kısmında belirli bir koni (±30 derece) taranır. Bu bölge içerisinde `obstacle_threshold_m` (örn. 0.8m) mesafesinden daha yakın bir engel algılanırsa kaçınma protokolü tetiklenir.
- **Kaçınma Durum Makinesi (State Machine):**
  1. **`AVOID_SEEK`:** Engel yoksa hedefe doğru ilerlenir. Koni içinde engel görülürse `AVOID_TURN` durumuna geçilir.
  2. **`AVOID_TURN`:** Robot, engel yönünden kaçmak için olduğu yerde sabit bir açı (örn. 50 derece) kadar döner.
  3. **`AVOID_FWD`:** Dönüş tamamlandıktan sonra, engelin yanından güvenle geçmek için sabit bir mesafe (0.8m) düz ilerlenir. Daha sonra engelin atlatıldığı varsayılarak tekrar hedefe dönülür.

## 6. Karşılaşılan Problemler ve Çözüm Yaklaşımları

Proje geliştirme sürecinde iki önemli mühendislik problemi tespit edilmiş ve başarıyla çözülmüştür:

### Problem 1: Engel Kaçınmada Salınım (Oscillation) Olgusu
- **Sorun:** İlk state machine tasarımında, robot engeli algıladığında hesaplanan geometrik kaçınma noktasına gidiyor ve "engelden uzaklaşıldı" mantığı ile tekrar hedefe yöneliyordu. Ancak hedefe giden yeni vektör engelin üzerinden geçtiği için robot tekrar engeli algılayıp kilitleniyor (salınım/oscillation yaşıyor) ve sensör/Lidar kalitesinden bağımsız olarak ilerleyemiyordu.
- **Çözüm:** Sorunun donanımsal değil, durum makinesinin karar mekanizmasında olduğu tespit edildi. Kaçınma noktasına gitmek yerine, robotun engelin "tamamen yanından" ve önünden geçene kadar körlemesine bir kaçış vektöründe ilerleyeceği (`AVOID_FWD`) daha otonom ve kararlı bir yapıya geçildi. Kaçış şartı, belirli bir mesafe aşımına bağlandı.

### Problem 2: Legged Robot Odometry Drift (Ayak Kayması)
- **Sorun:** Dört ayaklı (quadruped) robotların simülasyonlarında, bacak kinematiğinden hesaplanan odometri verisi, ayakların zeminde kayması (slip) nedeniyle zaman içinde gerçek konumdan ciddi şekilde sapmaktadır (drift). Robot kare waypoint rotası çizerken biriken bu hata, başlangıç noktasına döndüğünü zannetmesine rağmen simülasyonda metrelerce uzağa gitmesine neden olmuştur.
- **Çözüm:** Simülasyon fiziğinin kısıtlamasını baypas etmek amacıyla, standart `/odom` sensör verisi yerine, Gazebo'nun sağladığı mutlak konum verisi olan `/odom/ground_truth` topic'i kullanılmıştır. Bu sayede pozisyon hatası %100 oranında giderilmiş ve hedefleme kusursuz hale getirilmiştir.

## 7. Geliştirilebilecek Noktalar
- **Gerçek Dünya Entegrasyonu (State Estimation):** Simülasyonda uygulanan Ground Truth çözümü fiziksel bir robota aktarılamaz. Gerçek bir robota geçişte, `/odom` verisindeki drift problemini çözmek için IMU ve Leg Kinematics verilerini birleştiren bir EKF (Extended Kalman Filter) veya LiDAR tabanlı bir SLAM (örn. Cartographer, Fast-LIO) çözümü entegre edilmelidir.
- **Lokal Planlayıcı (Local Planner):** Mevcut reaktif engel kaçınma sistemi (Dur, Dön, İlerle) dinamik olarak çalışan basit ve etkili bir yöntem olsa da karmaşık labirent ortamlarında kısıtlı kalabilir. İlerleyen süreçte Nav2 entegrasyonu ile TEB Local Planner veya DWA gibi yörünge optimizasyon algoritmaları eklenebilir.

## 8. Kaynaklar
- ROS 2 Humble Documentation
- Unitree Robotics Go2 ROS2 Packages (`unitree_ros2`)
- CHAMP Quadruped Controller Framework
- Gazebo Simülasyon API ve Dökümantasyonu
