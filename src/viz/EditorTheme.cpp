#include "EditorTheme.h"
#include "imgui.h"

namespace vizrt {

void applyEditorTheme() {
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 6.0f;
    style.ChildRounding = 4.0f;
    style.FrameRounding = 4.0f;
    style.PopupRounding = 4.0f;
    style.ScrollbarRounding = 6.0f;
    style.GrabRounding = 4.0f;
    style.TabRounding = 4.0f;
    style.WindowBorderSize = 1.0f;
    style.FrameBorderSize = 0.0f;
    style.PopupBorderSize = 1.0f;
    style.WindowPadding = ImVec2(10.0f, 10.0f);
    style.FramePadding = ImVec2(8.0f, 4.0f);
    style.ItemSpacing = ImVec2(8.0f, 5.0f);
    style.ItemInnerSpacing = ImVec2(5.0f, 4.0f);
    style.IndentSpacing = 16.0f;
    style.ScrollbarSize = 12.0f;
    style.GrabMinSize = 8.0f;
    style.WindowMenuButtonPosition = ImGuiDir_None;

    ImVec4* C = style.Colors;
    // Text
    C[ImGuiCol_Text] = {0.92f, 0.93f, 0.94f, 1.00f};
    C[ImGuiCol_TextDisabled] = {0.50f, 0.52f, 0.54f, 1.00f};
    // Backgrounds - deep charcoal with subtle blue undertone
    C[ImGuiCol_WindowBg] = {0.10f, 0.10f, 0.12f, 1.00f};
    C[ImGuiCol_ChildBg] = {0.12f, 0.12f, 0.14f, 1.00f};
    C[ImGuiCol_PopupBg] = {0.13f, 0.13f, 0.16f, 0.98f};
    // Borders - subtle, not distracting
    C[ImGuiCol_Border] = {0.22f, 0.23f, 0.28f, 0.70f};
    C[ImGuiCol_BorderShadow] = {0.00f, 0.00f, 0.00f, 0.00f};
    // Frames - input fields, sliders
    C[ImGuiCol_FrameBg] = {0.16f, 0.17f, 0.20f, 1.00f};
    C[ImGuiCol_FrameBgHovered] = {0.22f, 0.23f, 0.28f, 1.00f};
    C[ImGuiCol_FrameBgActive] = {0.18f, 0.40f, 0.72f, 1.00f};
    // Title
    C[ImGuiCol_TitleBg] = {0.08f, 0.08f, 0.10f, 1.00f};
    C[ImGuiCol_TitleBgActive] = {0.12f, 0.13f, 0.17f, 1.00f};
    C[ImGuiCol_TitleBgCollapsed] = {0.08f, 0.08f, 0.10f, 0.80f};
    // Menu & scrollbar
    C[ImGuiCol_MenuBarBg] = {0.11f, 0.11f, 0.14f, 1.00f};
    C[ImGuiCol_ScrollbarBg] = {0.06f, 0.06f, 0.08f, 1.00f};
    C[ImGuiCol_ScrollbarGrab] = {0.28f, 0.30f, 0.36f, 1.00f};
    C[ImGuiCol_ScrollbarGrabHovered] = {0.38f, 0.40f, 0.48f, 1.00f};
    C[ImGuiCol_ScrollbarGrabActive] = {0.48f, 0.52f, 0.62f, 1.00f};
    // Checks, sliders - teal-blue accent
    C[ImGuiCol_CheckMark] = {0.28f, 0.72f, 0.92f, 1.00f};
    C[ImGuiCol_SliderGrab] = {0.28f, 0.56f, 0.82f, 1.00f};
    C[ImGuiCol_SliderGrabActive] = {0.36f, 0.66f, 0.94f, 1.00f};
    // Buttons - clean neutral with accent on active
    C[ImGuiCol_Button] = {0.20f, 0.21f, 0.26f, 1.00f};
    C[ImGuiCol_ButtonHovered] = {0.28f, 0.30f, 0.38f, 1.00f};
    C[ImGuiCol_ButtonActive] = {0.22f, 0.50f, 0.82f, 1.00f};
    // Collapsing headers
    C[ImGuiCol_Header] = {0.18f, 0.19f, 0.24f, 1.00f};
    C[ImGuiCol_HeaderHovered] = {0.26f, 0.28f, 0.36f, 1.00f};
    C[ImGuiCol_HeaderActive] = {0.22f, 0.50f, 0.82f, 1.00f};
    // Separators
    C[ImGuiCol_Separator] = {0.22f, 0.23f, 0.28f, 1.00f};
    C[ImGuiCol_SeparatorHovered] = {0.28f, 0.56f, 0.88f, 0.78f};
    C[ImGuiCol_SeparatorActive] = {0.32f, 0.62f, 0.94f, 1.00f};
    // Resize & drag
    C[ImGuiCol_ResizeGrip] = {0.22f, 0.23f, 0.28f, 0.40f};
    C[ImGuiCol_ResizeGripHovered] = {0.28f, 0.56f, 0.88f, 0.67f};
    C[ImGuiCol_ResizeGripActive] = {0.32f, 0.62f, 0.94f, 0.95f};
    // Tabs - clean with active highlight
    C[ImGuiCol_Tab] = {0.14f, 0.15f, 0.19f, 1.00f};
    C[ImGuiCol_TabHovered] = {0.26f, 0.28f, 0.36f, 1.00f};
    C[ImGuiCol_TabActive] = {0.20f, 0.22f, 0.28f, 1.00f};
    C[ImGuiCol_TabUnfocused] = {0.11f, 0.11f, 0.14f, 1.00f};
    C[ImGuiCol_TabUnfocusedActive] = {0.16f, 0.17f, 0.22f, 1.00f};
    // Nav & misc
    C[ImGuiCol_NavHighlight] = {0.28f, 0.62f, 0.94f, 1.00f};
    C[ImGuiCol_TextSelectedBg] = {0.22f, 0.50f, 0.82f, 0.45f};
    C[ImGuiCol_DragDropTarget] = {0.28f, 0.68f, 0.96f, 0.90f};
}

} // namespace vizrt
