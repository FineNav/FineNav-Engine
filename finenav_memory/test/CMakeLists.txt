ament_add_gtest(test_json_file_memory_store
        test_json_file_memory_store.cpp
)
target_link_libraries(test_json_file_memory_store finenav_memory)

ament_add_gtest(test_semantic_memory
        test_semantic_memory.cpp
)
target_link_libraries(test_semantic_memory finenav_memory)
