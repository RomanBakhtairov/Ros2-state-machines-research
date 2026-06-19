data class TreeNode<T>(
    val value: T,
    val left: TreeNode<T>? = null,
    val right: TreeNode<T>? = null,
)

fun <T> breadthFirstTraversal(root: TreeNode<T>?): List<T> {
    if (root == null) {
        return emptyList()
    }

    val result = mutableListOf<T>()
    val queue = ArrayDeque<TreeNode<T>>()
    queue.addLast(root)

    while (queue.isNotEmpty()) {
        val current = queue.removeFirst()
        result.add(current.value)

        current.left?.let(queue::addLast)
        current.right?.let(queue::addLast)
    }

    return result
}

fun main() {
    val tree = TreeNode(
        value = 1,
        left = TreeNode(2, TreeNode(4), TreeNode(5)),
        right = TreeNode(3, TreeNode(6), TreeNode(7)),
    )

    println(breadthFirstTraversal(tree))
}
