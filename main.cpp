#include <Novice.h>
#include <cmath>

#ifdef _DEBUG
#include <imgui.h>
#endif

const char kWindowTitle[] = "LC1C_14_コウケンリュウ";
const float kEpsilon = 1.0e-6f;
const float kDeltaTime = 1.0f / 60.0f;
const float kCarADuration = 3.0f;

// 2次元ベクトル
struct Vector2 {
	float x;
	float y;
};

// ベクトルの加算
Vector2 operator+(const Vector2& lhs, const Vector2& rhs) {
	return {lhs.x + rhs.x, lhs.y + rhs.y};
}

// ベクトルの減算
Vector2 operator-(const Vector2& lhs, const Vector2& rhs) {
	return {lhs.x - rhs.x, lhs.y - rhs.y};
}

// ベクトルのスカラー倍
Vector2 operator*(float scalar, const Vector2& vector) {
	return {scalar * vector.x, scalar * vector.y};
}

// 数を右に書いたスカラー倍
Vector2 operator*(const Vector2& vector, float scalar) {
	return scalar * vector;
}

// ベクトルの長さ
float Length(const Vector2& vector) {
	return std::hypot(vector.x, vector.y);
}

// ベクトルの正規化
Vector2 Normalize(const Vector2& vector) {
	float length = Length(vector);
	if (length <= kEpsilon) {
		return {0.0f, 0.0f};
	}
	return (1.0f / length) * vector;
}

// 2次ベジェ曲線上の位置を求める
Vector2 Bezier(const Vector2& p0, const Vector2& p1, const Vector2& p2, float t) {
	float oneMinusT = 1.0f - t;
	return (oneMinusT * oneMinusT) * p0 + (2.0f * oneMinusT * t) * p1 + (t * t) * p2;
}

// 手で微分した2次ベジェ曲線の接線ベクトルを求める
Vector2 BezierDerivative(const Vector2& p0, const Vector2& p1, const Vector2& p2, float t) {
	return (2.0f * (1.0f - t)) * (p1 - p0) + (2.0f * t) * (p2 - p1);
}

// 今回の制御点は画面座標（y下向き、単位はpx）
const Vector2 kP0 = {200.0f, 570.0f};
const Vector2 kP1 = {800.0f, 70.0f};
const Vector2 kP2 = {1080.0f, 570.0f};
const int kRoadSegments = 200;
const unsigned int kColorRoad = 0xB0D8FFFF;
const unsigned int kColorCarA = 0xFFD040FF;
const unsigned int kColorCarB = 0x80FF80FF;

struct Car {
	float t = 0.0f;
	Vector2 position = kP0;
	Vector2 tangent = BezierDerivative(kP0, kP1, kP2, 0.0f);
	float measuredSpeed = 0.0f;
};

void AdvanceCar(Car& car, float deltaT) {
	car.t += deltaT;
	bool restarted = car.t >= 1.0f;
	if (restarted) {
		car.t = 0.0f;
	}

	Vector2 nextPosition = Bezier(kP0, kP1, kP2, car.t);
	// 始点に戻るフレームは、位置が飛ぶので計測を飛ばす。
	if (!restarted) {
		car.measuredSpeed = Length(nextPosition - car.position) / kDeltaTime;
	}
	car.position = nextPosition;
	car.tangent = BezierDerivative(kP0, kP1, kP2, car.t);
}

// 画面座標で線を描く
void DrawScreenLine(const Vector2& start, const Vector2& end, unsigned int color) {
	Novice::DrawLine(static_cast<int>(start.x), static_cast<int>(start.y),
		static_cast<int>(end.x), static_cast<int>(end.y), color);
}

// tを細かく区切って道を折れ線で描く
void DrawBezierRoad(const Vector2& p0, const Vector2& p1, const Vector2& p2) {
	for (int index = 0; index < kRoadSegments; ++index) {
		float t0 = static_cast<float>(index) / static_cast<float>(kRoadSegments);
		float t1 = static_cast<float>(index + 1) / static_cast<float>(kRoadSegments);
		DrawScreenLine(Bezier(p0, p1, p2, t0), Bezier(p0, p1, p2, t1), kColorRoad);
	}
}

// 接線方向を向く三角形を描く。
void DrawCar(const Car& car, unsigned int color) {
	Vector2 forward = Normalize(car.tangent);
	Vector2 side = {-forward.y, forward.x};
	Vector2 tip = car.position + forward * 20.0f;
	Vector2 back = car.position - forward * 12.0f;
	Vector2 right = back + side * 12.0f;
	Vector2 left = back - side * 12.0f;
	Novice::DrawTriangle(static_cast<int>(tip.x), static_cast<int>(tip.y),
		static_cast<int>(right.x), static_cast<int>(right.y),
		static_cast<int>(left.x), static_cast<int>(left.y), color, kFillModeSolid);
}

void DrawSpeedUI(const Car& carA, const Car& carB, float& targetSpeed) {
#ifdef _DEBUG
	ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_Once);
	ImGui::SetNextWindowSize(ImVec2(360.0f, 165.0f), ImGuiCond_Once);
	if (ImGui::Begin("MT4_02_02 - Bezier Speed")) {
		ImGui::SliderFloat("Car B target", &targetSpeed, 100.0f, 800.0f, "%.0f px/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::Separator();
		ImGui::TextColored(ImVec4(1.0f, 0.82f, 0.25f, 1.0f), "Car A measured: %.1f px/s", carA.measuredSpeed);
		ImGui::TextColored(ImVec4(0.5f, 1.0f, 0.5f, 1.0f), "Car B measured: %.1f px/s", carB.measuredSpeed);
		ImGui::Text("Car B |B'(t)|: %.1f px", Length(carB.tangent));
	}
	ImGui::End();
#else
	Novice::ScreenPrintf(20, 20, "Car A measured: %.1f px/s", carA.measuredSpeed);
	Novice::ScreenPrintf(20, 46, "Car B measured: %.1f px/s / target: %.0f px/s", carB.measuredSpeed, targetSpeed);
	Novice::ScreenPrintf(20, 72, "Car B |B'(t)|: %.1f px", Length(carB.tangent));
#endif
}

// Windowsアプリでのエントリーポイント(main関数)
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {

	// ライブラリの初期化
	Novice::Initialize(kWindowTitle, 1280, 720);

	// キー入力結果を受け取る箱
	char keys[256] = {0};
	char preKeys[256] = {0};

	Car carA;
	Car carB;
	float targetSpeed = 350.0f;

	// ウィンドウの×ボタンが押されるまでループ
	while (Novice::ProcessMessage() == 0) {
		// フレームの開始
		Novice::BeginFrame();

		// キー入力を受け取る
		memcpy(preKeys, keys, 256);
		Novice::GetHitKeyStateAll(keys);

		///
		/// ↓更新処理ここから
		///

		AdvanceCar(carA, kDeltaTime / kCarADuration);
		// 接線の長さで割り、1フレームの移動距離を t の増分に直す。
		AdvanceCar(carB, targetSpeed * kDeltaTime / Length(carB.tangent));

		///
		/// ↑更新処理ここまで
		///

		///
		/// ↓描画処理ここから
		///

		DrawBezierRoad(kP0, kP1, kP2);
		DrawCar(carA, kColorCarA);
		DrawCar(carB, kColorCarB);
		DrawSpeedUI(carA, carB, targetSpeed);
		Novice::ScreenPrintf(20, 685, "ESC : exit");

		///
		/// ↑描画処理ここまで
		///

		// フレームの終了
		Novice::EndFrame();

		// ESCキーが押されたらループを抜ける
		if (preKeys[DIK_ESCAPE] == 0 && keys[DIK_ESCAPE] != 0) {
			break;
		}
	}

	// ライブラリの終了
	Novice::Finalize();
	return 0;
}
