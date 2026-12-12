
-- ============================================================
-- MeshEdge  
-- ============================================================

workspace "MeshEdge"
    configurations { "Debug", "Release" }
    platforms { "x64" }

project "MeshEdge"
    kind "ConsoleApp"
    language "C++"

    -- Output locations
    targetdir "bin/%{cfg.buildcfg}"
    objdir "obj/%{cfg.buildcfg}"

    -- Source files and headers
    files {
        "src/**.cpp",
        "src/**.h",
        "src/**.hpp",
        "vendor/Glad2/src/**",
        "vendor/glm/glm/**.hpp",
        "vendor/glm/glm/**.inl",
        "icons/**.bmp"
    }

    -- Include directories
    includedirs {
        "src",
        "src/includes",
        "vendor/SDL2/include",
        "vendor/Glad2/include",
        "vendor/glm"
    }

    -- Windows / MSVC - Use VS2022 toolset v145
    filter "system:windows"
        toolset "v145"  
        defines {
            "SDL_MAIN_HANDLED"
        }

        -- C++20 standard
        buildoptions {
            "/std:c++20",
            "/FS"  
        }

        postbuildcommands {
            'if not exist "%{cfg.targetdir}\\icons" mkdir "%{cfg.targetdir}\\icons"',
            'copy /Y "icons\\*.bmp" "%{cfg.targetdir}\\icons\\"'
        }

        links {
            "kernel32",
            "setupapi",
            "winmm",
            "imm32",
            "version",
            "ole32",
            "oleaut32",
            "uuid",
            "advapi32",
            "shell32",
            "user32",
            "gdi32",
            "dinput8",
            "opengl32"
        }

    -- Debug
    filter "configurations:Debug"
        symbols "On"
        optimize "Off"
        libdirs {
            "vendor/SDL2/build/Debug"
        }
        links {
            "SDL2-staticd"
        }

        defines {
            "DEBUG",
            "_DEBUG"
        }

    -- Release
    filter "configurations:Release"
        symbols "Off"
        optimize "Full"
        libdirs {
            "vendor/SDL2/build/Release"
        }
        links {
            "SDL2-static"
        }

        defines {
            "NDEBUG"
        }

    -- macOS
    filter "system:macosx"
        links {
            "SDL2",
            "OpenGL.framework"
        }

    -- Linux
    filter "system:linux"
        links {
            "SDL2",
            "GL",
            "dl",
            "pthread"
        }

        buildoptions {
            "-Wall",
            "-Wextra"
        }

    -- Reset filters
    filter {}
